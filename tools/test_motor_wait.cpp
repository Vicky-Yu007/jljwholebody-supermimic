// Offline Linux regression test. Link the driver sources directly with
// -Wl,--wrap=socket,--wrap=setsockopt,--wrap=ioctl,--wrap=bind -pthread -lyaml-cpp.
// The transport sees only an anonymous pair of AF_UNIX datagram sockets.
#include "jljwholebody_hardware/dm_motor_driver.hpp"
#include "jljwholebody_hardware/dm_motor_manager.hpp"

#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cstdarg>
#include <future>
#include <iostream>
#include <stdexcept>
#include <string>
#include <thread>

namespace dm = jljwholebody_hardware::dm_motor;
using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;

static int endpoint = -1;
static int peer = -1;

extern "C" int __wrap_socket(int domain, int type, int protocol)
{
  if (domain != PF_CAN || type != SOCK_RAW || protocol != CAN_RAW || peer >= 0) {
    errno = EINVAL;
    return -1;
  }
  int ends[2];
  if (::socketpair(AF_UNIX, SOCK_DGRAM | SOCK_CLOEXEC, 0, ends) != 0) {
    return -1;
  }
  peer = ends[1];
  endpoint = ends[0];
  return endpoint;
}

extern "C" int __real_setsockopt(int, int, int, const void *, socklen_t);
extern "C" int __wrap_setsockopt(int fd, int level, int opt, const void * val, socklen_t len)
{
  if (fd == endpoint && level == SOL_SOCKET) {
    return __real_setsockopt(fd, level, opt, val, len);  // Real kernel RX timestamps.
  }
  return (fd == endpoint && level == SOL_CAN_RAW && opt == CAN_RAW_FD_FRAMES) ? 0 : -1;
}

extern "C" int __wrap_ioctl(int fd, unsigned long op, ...)
{
  if (fd != endpoint || op != SIOCGIFINDEX) {
    return -1;
  }
  va_list args;
  va_start(args, op);
  va_arg(args, struct ifreq *)->ifr_ifindex = 1;
  va_end(args);
  return 0;
}

extern "C" int __wrap_bind(int fd, const sockaddr * addr, socklen_t len)
{
  return (fd == endpoint && addr->sa_family == AF_CAN && len == sizeof(sockaddr_can)) ? 0 : -1;
}

static void check(bool ok, const std::string & message)
{
  if (!ok) {
    throw std::runtime_error(message);
  }
}

static void inject(const canfd_frame & frame, size_t mtu = CANFD_MTU)
{
  check(::send(peer, &frame, mtu, MSG_DONTWAIT) == static_cast<ssize_t>(mtu), "inject failed");
}

static std::shared_ptr<dm::SocketCanTransport> isolated_transport()
{
  auto transport = std::make_shared<dm::SocketCanTransport>("!mock-only");
  int domain = -1;
  socklen_t size = sizeof(domain);
  check(peer >= 0 && ::getsockopt(endpoint, SOL_SOCKET, SO_DOMAIN, &domain, &size) == 0 &&
    domain == AF_UNIX, "expected an isolated Unix socket pair");
  return transport;
}

static void test_wire_formats()
{
  // Alternate formats on one socket. The real wire size, not the payload length,
  // distinguishes a classic frame from an FD frame carrying the same data.
  auto transport = isolated_transport();
  auto round_trip = [&](bool fd, bool brs, size_t length, bool extended = false) {
      dm::CanFrame frame;
      frame.is_fd = fd;
      frame.bitrate_switch = brs;
      frame.size = length;
      frame.is_extended_id = extended;
      frame.arbitration_id = extended ? CAN_EFF_MASK : 0x13U;
      for (size_t i = 0; i < length; ++i) {
        frame.data[i] = static_cast<uint8_t>(i + 1);
      }
      transport->send(frame);
      canfd_frame wire {};
      const ssize_t mtu = fd ? CANFD_MTU : CAN_MTU;
      check(::recv(peer, &wire, sizeof(wire), MSG_DONTWAIT | MSG_TRUNC) == mtu,
        fd ? "wrong FD frame MTU" : "wrong classic frame MTU");
      check(wire.can_id == (frame.arbitration_id | (extended ? CAN_EFF_FLAG : 0U)) &&
        wire.len == length && (wire.flags & CANFD_BRS) == (fd && brs ? CANFD_BRS : 0) &&
        std::equal(wire.data, wire.data + length, frame.data.begin()), "wrong CAN wire fields");
      if (!fd) {
        check(wire.flags == 0, "nonzero classic padding");
        wire.flags = CANFD_BRS;  // A classic padding byte must never enable BRS on RX.
      }
      inject(wire, mtu);
      const auto rx = transport->receive(20ms);
      check(rx && rx->is_fd == fd && rx->bitrate_switch == (fd && brs) &&
        rx->is_extended_id == extended && rx->arbitration_id == frame.arbitration_id &&
        rx->size == length && rx->data == frame.data, "incorrect decoded frame");
    };
  round_trip(false, true, 4);
  round_trip(true, false, 4);
  round_trip(false, false, 8);
  round_trip(true, true, 8);
  round_trip(true, true, 64, true);
  round_trip(false, true, 8, true);
  auto reject = [&](bool fd, size_t length, bool extended, uint32_t id) {
      dm::CanFrame frame;
      frame.is_fd = fd;
      frame.size = length;
      frame.is_extended_id = extended;
      frame.arbitration_id = id;
      try {
        transport->send(frame);
        throw std::runtime_error("invalid frame accepted");
      } catch (const std::invalid_argument &) {
        pollfd pending {peer, POLLIN, 0};
        check(::poll(&pending, 1, 0) == 0, "invalid frame was sent");
      }
    };
  reject(false, 9, false, 0x13);
  reject(true, 65, false, 0x13);
  for (bool fd : {false, true}) {
    reject(fd, 8, false, CAN_SFF_MASK + 1U);
    reject(fd, 8, true, CAN_EFF_MASK + 1U);
  }
  ::close(peer);
  peer = -1;
  std::cout << "PASS mixed classic/FD frames, BRS, 0x13, extended IDs and invalid frame rejection\n";
}

static void test_motor_formats(const char * fixture)
{
  // Only parse the fixture. Never construct a manager with actual CAN transports.
  const auto motors = dm::MotorManager::inspect_config(fixture);
  check(motors.size() == 4 && peer < 0, "expected four offline motor configs");
  auto transport = isolated_transport();
  for (size_t i = 0; i < motors.size(); ++i) {
    const auto & cfg = motors[i];
    const bool fd = i == 1 || i == 2;
    const bool brs = i == 2 || i == 3;
    check(cfg.use_can_fd == fd && cfg.bitrate_switch == brs, "CAN config precedence");
    const ssize_t mtu = fd ? CANFD_MTU : CAN_MTU;
    auto sent = [&](const dm::CanFrame & request) {
        transport->send(request);
        canfd_frame packet {};
        check(::recv(peer, &packet, sizeof(packet), MSG_DONTWAIT | MSG_TRUNC) == mtu &&
          packet.flags == (fd && brs ? CANFD_BRS : 0), "motor frame format");
        return packet;
      };
    const auto read = sent(dm::protocol::build_register_read_frame(cfg, 0x08));
    check(read.can_id == 0x7FF && read.len == 4 && read.data[0] == 3 &&
      read.data[1] == 0 && read.data[2] == 0x33 && read.data[3] == 8, "ESC_ID query");
    for (const auto & frame : {dm::protocol::build_mit_frame(cfg, {}),
      dm::protocol::build_mit_frame_unclamped(cfg, {})})
    {
      const auto mit = sent(frame);
      check(mit.can_id == 3 && mit.len == 8, "MIT packet");
    }
    for (bool fd_reply : {false, true}) {
      canfd_frame packet {};
      packet.can_id = 0x13;
      packet.len = 8;
      packet.data[0] = 3;
      packet.data[2] = 0x33;
      packet.data[3] = 8;
      packet.data[4] = 3;
      packet.flags = fd_reply ? 0x0d : 0;  // Include extra observed FD flags.
      inject(packet, fd_reply ? CANFD_MTU : CAN_MTU);
      const auto rx = transport->receive(20ms);
      check(rx && rx->is_fd == fd_reply, "missing register response");
      const auto reply = dm::protocol::decode_register_reply(*rx, cfg, 0x33, 8);
      check(reply && dm::protocol::register_reply_to_u32(*reply) == 3 &&
        !dm::protocol::decode_feedback_frame(*rx, cfg), "0x13 register vs feedback");
      auto state = *rx;
      state.data[0] = 0x13;
      state.size = 7;
      check(dm::protocol::decode_feedback_frame(state, cfg).has_value(), "7-byte status");
      state.size = 8;
      check(dm::protocol::decode_feedback_frame(state, cfg).has_value(), "8-byte status");
      state.is_extended_id = true;
      auto invalid = *rx;
      invalid.is_extended_id = true;
      check(!dm::protocol::decode_feedback_frame(state, cfg) &&
        !dm::protocol::decode_register_reply(invalid, cfg, 0x33, 8), "extended ID alias");
      state.is_extended_id = invalid.is_extended_id = false;
      state.size = invalid.size = 12;
      check(!dm::protocol::decode_feedback_frame(state, cfg) &&
        !dm::protocol::decode_register_reply(invalid, cfg, 0x33, 8), "oversize alias");
    }
  }
  ::close(peer);
  peer = -1;
  std::cout << "PASS YAML defaults/interface/motor, 4340/4340P MIT and 0x13 replies\n";
}

enum class Case {
  Enable, Disable, Classic, CrossReply, Filter, Register, Stale, Fault, WrongStatus,
  NoReply, Traffic, LastAllowed, BeyondCap, Zero
};

static double trial(Case test, unsigned id = 3)
{
  dm::MotorConfig cfg;
  cfg.name = "mock";
  cfg.interface_name = "!mock-only";
  cfg.can_id = id;
  cfg.master_id = 0x10 + id;
  cfg.model = "4340P";
  cfg.use_can_fd = test != Case::Classic;
  auto transport = isolated_transport();
  dm::DmMotorDriver motor(cfg, transport);
  const bool disable = test == Case::Disable || test == Case::Register;
  const auto timeout = test == Case::Zero ? 0ms : 100ms;
  canfd_frame reply {};
  reply.can_id = cfg.master_id;
  reply.len = 8;
  reply.data[0] = (disable ? 0 : 0x10) | id;
  reply.data[6] = 24;
  if (test == Case::Stale) {
    inject(reply);
    std::this_thread::sleep_for(2ms);
  }

  auto responder = std::async(std::launch::async, [&]() {
    pollfd request {peer, POLLIN, 0};
    check(::poll(&request, 1, 500) == 1, "missing request");
    canfd_frame sent {};
    const ssize_t mtu = cfg.use_can_fd ? CANFD_MTU : CAN_MTU;
    check(::recv(peer, &sent, sizeof(sent), MSG_DONTWAIT) == mtu &&
      sent.can_id == id && sent.len == 8 && sent.data[7] == (disable ? 0xfd : 0xfc),
      "incorrect request");
    if (test == Case::NoReply || test == Case::Zero || test == Case::Stale) {
      return;
    }
    std::this_thread::sleep_for(2ms);
    auto bad = reply;
    bad.data[6] = 61;  // A false positive cannot be mistaken for the final good reply.
    if (test == Case::Traffic) {
      ++bad.can_id;
      const auto until = Clock::now() + 170ms;
      do {
        inject(bad);
        std::this_thread::sleep_for(3ms);
      } while (Clock::now() < until);
      return;
    }
    if (test == Case::LastAllowed || test == Case::BeyondCap) {
      ++bad.can_id;
      const int count = test == Case::LastAllowed ? 63 : 64;
      for (int i = 0; i < count; ++i) {
        inject(bad);
      }
    }
    if (test == Case::Filter || test == Case::Classic) {
      ++bad.can_id;
      inject(bad, mtu);  // Wrong arbitration ID.
      bad.can_id = reply.can_id;
      ++bad.data[0];
      inject(bad, mtu);  // Wrong motor on the right ID.
      bad.data[0] = reply.data[0];
      bad.len = 6;
      inject(bad, mtu);
      bad.len = reply.len;
      for (auto flag : {CAN_RTR_FLAG, CAN_ERR_FLAG, CAN_EFF_FLAG}) {
        bad.can_id = reply.can_id | flag;
        inject(bad, mtu);
      }
      std::this_thread::sleep_for(3ms);
    }
    if (test == Case::Register) {
      // ESC_ID register response starts with the same byte as a disabled motor.
      bad.data[0] = id;
      bad.data[2] = dm::protocol::kRegisterReadOpcode;
      bad.data[3] = 0x08;
      bad.data[4] = id;
      bad.data[6] = 0;
      bad.len = 7;
      inject(bad);
      bad.len = 8;
      inject(bad);
      std::this_thread::sleep_for(3ms);
    }
    if (test == Case::Fault || test == Case::WrongStatus) {
      bad.data[0] = (test == Case::Fault ? 0xa0 : 0) | id;
      inject(bad);
      std::this_thread::sleep_for(3ms);  // Later success cannot mask this failure.
    }
    inject(reply, test == Case::CrossReply ? CAN_MTU : mtu);
  });
  const auto start = Clock::now();
  const auto result = disable ? motor.disable(timeout) : motor.enable(timeout);
  const double ms = std::chrono::duration<double, std::milli>(Clock::now() - start).count();
  responder.get();
  pollfd extra {peer, POLLIN, 0};
  check(::poll(&extra, 1, 0) == 0, "unexpected retry");
  ::close(peer);
  peer = -1;

  if (test == Case::Fault || test == Case::WrongStatus) {
    const auto status = test == Case::Fault ? dm::MotorStatus::kOverCurrent : dm::MotorStatus::kDisabled;
    check(!result.success && result.state && result.state->status == status,
      "failed to report the first unsuccessful status");
  } else if (test == Case::NoReply || test == Case::Traffic ||
    test == Case::Zero || test == Case::Stale || test == Case::BeyondCap)
  {
    check(!result.success && !result.state && !motor.last_state(), "accepted invalid/stale feedback");
  } else {
    const auto expected = disable ? dm::MotorStatus::kDisabled : dm::MotorStatus::kEnabled;
    check(result.success && result.state && result.state->valid &&
      result.state->status == expected && result.state->mos_temperature_c == 24 &&
      motor.last_state() && motor.last_state()->status == expected, "bad feedback: " + result.message);
  }
  return ms;
}

int main(int argc, char ** argv)
{
  try {
    // Abort before constructing a transport if the socket wrapper was omitted.
    auto * volatile open_socket = &::socket;
    check(open_socket == &__wrap_socket, "missing --wrap=socket");
    if (argc == 2 && std::string(argv[1]) == "--benchmark") {
      // Measured per-axis waits in ms, with 2 ms synthetic reply latency.
      for (unsigned count : {9, 8, 6, 6}) {
        for (unsigned id = 1; id <= count; ++id) {
          std::cout << trial(Case::Enable, id) << ' ';
        }
      }
      std::cout << '\n';
      return 0;
    }
    check(argc == 1 || (argc == 3 && std::string(argv[1]) == "--fixture"),
      "usage: test_motor_wait [--benchmark | --fixture test.yaml]");
    test_wire_formats();
    if (argc == 3) {
      test_motor_formats(argv[2]);
    }
    auto run = [](const char * name, Case test, double lower, double upper) {
        std::cout << name << std::flush;
        const auto ms = trial(test);
        std::cout << " " << ms << " ms\n";
        check(ms >= lower && ms < upper, std::string(name) + " outside expected time window");
      };
    run("enable", Case::Enable, 1, 70);
    run("disable", Case::Disable, 1, 70);
    run("classic_8", Case::Classic, 4, 70);
    run("fd_to_classic", Case::CrossReply, 1, 70);
    run("filter", Case::Filter, 4, 70);
    run("register_is_not_disabled", Case::Register, 4, 70);
    run("fault", Case::Fault, 1, 70);
    run("wrong_status", Case::WrongStatus, 1, 70);
    run("stale", Case::Stale, 98, 150);
    run("no_reply", Case::NoReply, 98, 150);
    run("unrelated_traffic", Case::Traffic, 98, 150);
    run("valid_frame_64", Case::LastAllowed, 1, 70);
    run("rejected_frame_65", Case::BeyondCap, 1, 70);
    run("zero_timeout", Case::Zero, 0, 30);
    std::cout << "PASS isolated driver waits, one request per trial\n";
    return 0;
  } catch (const std::exception & error) {
    std::cerr << "FAIL: " << error.what() << '\n';
    return 1;
  }
}
