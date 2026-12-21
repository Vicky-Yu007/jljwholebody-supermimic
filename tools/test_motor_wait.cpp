// Offline Linux regression test. Link the driver sources directly with
// -Wl,--wrap=socket,--wrap=setsockopt,--wrap=ioctl,--wrap=bind -pthread.
// The transport sees only an anonymous pair of AF_UNIX datagram sockets.
#include "jljwholebody_hardware/dm_motor_driver.hpp"

#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>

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

enum class Case {
  Enable, Disable, Classic, Filter, Register, Stale, Fault, WrongStatus,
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
  auto transport = std::make_shared<dm::SocketCanTransport>(cfg.interface_name);
  int domain = -1;
  socklen_t size = sizeof(domain);
  check(peer >= 0 && ::getsockopt(endpoint, SOL_SOCKET, SO_DOMAIN, &domain, &size) == 0 &&
    domain == AF_UNIX, "expected an isolated Unix socket pair");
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
    check(::recv(peer, &sent, sizeof(sent), MSG_DONTWAIT) == CANFD_MTU &&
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
    if (test == Case::Filter) {
      ++bad.can_id;
      inject(bad);  // Wrong arbitration ID.
      bad.can_id = reply.can_id;
      ++bad.data[0];
      inject(bad);  // Wrong motor on the right ID.
      bad.data[0] = reply.data[0];
      bad.len = 6;
      inject(bad);
      bad.len = reply.len;
      for (auto flag : {CAN_RTR_FLAG, CAN_ERR_FLAG, CAN_EFF_FLAG}) {
        bad.can_id = reply.can_id | flag;
        inject(bad);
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
    inject(reply, test == Case::Classic ? CAN_MTU : CANFD_MTU);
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
    check(argc == 1, "usage: test_motor_wait [--benchmark]");
    auto run = [](const char * name, Case test, double lower, double upper) {
        std::cout << name << std::flush;
        const auto ms = trial(test);
        std::cout << " " << ms << " ms\n";
        check(ms >= lower && ms < upper, std::string(name) + " outside expected time window");
      };
    run("enable", Case::Enable, 1, 70);
    run("disable", Case::Disable, 1, 70);
    run("classic_8", Case::Classic, 1, 70);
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
