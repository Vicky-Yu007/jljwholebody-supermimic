#include "jljwholebody_hardware/socketcan_transport.hpp"

#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cstring>
#include <limits>
#include <stdexcept>

namespace jljwholebody_hardware::dm_motor
{

SocketCanTransport::SocketCanTransport(const std::string & interface_name)
: interface_name_(interface_name)
{
  socket_fd_ = ::socket(PF_CAN, SOCK_RAW, CAN_RAW);
  if (socket_fd_ < 0) {
    throw std::runtime_error(
            "Failed to create CAN socket for " + interface_name_ + ": " + std::strerror(errno));
  }

  int enable_can_fd = 1;
  if (::setsockopt(
        socket_fd_,
        SOL_CAN_RAW,
        CAN_RAW_FD_FRAMES,
        &enable_can_fd,
        sizeof(enable_can_fd)) < 0)
  {
    const auto message = "Failed to enable CAN FD on " + interface_name_ + ": " + std::strerror(errno);
    ::close(socket_fd_);
    socket_fd_ = -1;
    throw std::runtime_error(message);
  }

  // The kernel timestamps the incoming packet, not the later userspace decode.
  int timestamps = 1;
  if (::setsockopt(socket_fd_, SOL_SOCKET, SO_TIMESTAMPNS, &timestamps, sizeof(timestamps)) < 0) {
    const auto message = "Failed to enable RX timestamps on " + interface_name_ +
      ": " + std::strerror(errno);
    ::close(socket_fd_);
    socket_fd_ = -1;
    throw std::runtime_error(message);
  }

  struct ifreq ifr {};
  std::strncpy(ifr.ifr_name, interface_name_.c_str(), IFNAMSIZ - 1);
  if (::ioctl(socket_fd_, SIOCGIFINDEX, &ifr) < 0) {
    const auto message =
      "Failed to query interface index for " + interface_name_ + ": " + std::strerror(errno);
    ::close(socket_fd_);
    socket_fd_ = -1;
    throw std::runtime_error(message);
  }

  struct sockaddr_can addr {};
  addr.can_family = AF_CAN;
  addr.can_ifindex = ifr.ifr_ifindex;
  if (::bind(socket_fd_, reinterpret_cast<struct sockaddr *>(&addr), sizeof(addr)) < 0) {
    const auto message = "Failed to bind CAN socket for " + interface_name_ + ": " + std::strerror(errno);
    ::close(socket_fd_);
    socket_fd_ = -1;
    throw std::runtime_error(message);
  }
}

SocketCanTransport::~SocketCanTransport()
{
  if (socket_fd_ >= 0) {
    ::close(socket_fd_);
    socket_fd_ = -1;
  }
}

const std::string & SocketCanTransport::interface_name() const
{
  return interface_name_;
}

void SocketCanTransport::send(const CanFrame & frame)
{
  std::lock_guard<std::mutex> lock(io_mutex_);
  send_unlocked(frame);
}

void SocketCanTransport::send_unlocked(const CanFrame & frame) const
{
  if (frame.arbitration_id > (frame.is_extended_id ? CAN_EFF_MASK : CAN_SFF_MASK)) {
    throw std::invalid_argument("CAN ID out of range on " + interface_name_);
  }
  if (frame.size > (frame.is_fd ? CANFD_MAX_DLEN : CAN_MAX_DLEN)) {
    throw std::invalid_argument("CAN payload too long for selected format on " + interface_name_);
  }

  // SocketCAN distinguishes classic and FD by write size, even for identical
  // 8-byte payloads. Both structs share the ID, length and data offsets.
  struct canfd_frame native {};
  native.can_id = frame.is_extended_id ? (frame.arbitration_id | CAN_EFF_FLAG) : frame.arbitration_id;
  if (frame.is_fd && frame.bitrate_switch) {
    native.flags = CANFD_BRS;
  }
  native.len = static_cast<__u8>(frame.size);
  std::copy_n(frame.data.begin(), frame.size, native.data);

  const size_t mtu = frame.is_fd ? CANFD_MTU : CAN_MTU;
  const auto written = ::write(socket_fd_, &native, mtu);
  if (written != static_cast<ssize_t>(mtu)) {
    const auto reason = written < 0 ? std::strerror(errno) : "short write";
    throw std::runtime_error(
            "Failed to send CAN frame on " + interface_name_ + ": " + reason);
  }
}

bool SocketCanTransport::receive_matching(
  const CanFrame * request, const std::chrono::milliseconds timeout,
  const std::function<bool(const CanFrame &)> & matches)
{
  using namespace std::chrono;
  std::lock_guard<std::mutex> lock(io_mutex_);
  // SCM_TIMESTAMPNS uses CLOCK_REALTIME. Only use that clock for frame ordering.
  const auto before_write = system_clock::now();
  if (request) {
    send_unlocked(*request);
  }
  const auto deadline = steady_clock::now() + timeout;
  const bool timed = timeout.count() > 0;
  // Preserve the single-axis 64-frame cap. Unrelated frames never restart the timer.
  for (size_t i = 0; i < 64U; ++i) {
    const auto now = steady_clock::now();
    if (timed && now >= deadline) {
      break;
    }
    if (!wait_readable(timed ? ceil<milliseconds>(deadline - now) : milliseconds(0))) {
      break;
    }
    const auto frame = read_frame_unlocked(request ? &before_write : nullptr);
    if (timed && steady_clock::now() >= deadline) {
      break;
    }
    if (frame.size && matches(frame)) {
      return true;
    }
  }
  return false;
}

std::optional<CanFrame> SocketCanTransport::receive(const std::chrono::milliseconds timeout)
{
  std::lock_guard<std::mutex> lock(io_mutex_);
  if (!wait_readable(timeout)) {
    return std::nullopt;
  }
  return read_frame_unlocked();
}

std::vector<CanFrame> SocketCanTransport::receive_available(
  const std::chrono::milliseconds first_timeout,
  const size_t max_frames)
{
  std::vector<CanFrame> frames;
  std::lock_guard<std::mutex> lock(io_mutex_);

  const auto deadline = std::chrono::steady_clock::now() + first_timeout;
  while (frames.size() < max_frames) {
    std::chrono::milliseconds wait_timeout {0};
    if (frames.empty()) {
      wait_timeout = first_timeout;
    } else if (first_timeout.count() > 0) {
      const auto now = std::chrono::steady_clock::now();
      if (now >= deadline) {
        break;
      }

      wait_timeout = std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now);
    }

    if (!wait_readable(wait_timeout)) {
      break;
    }

    frames.emplace_back(read_frame_unlocked());
    while (frames.size() < max_frames && wait_readable(std::chrono::milliseconds(0))) {
      frames.emplace_back(read_frame_unlocked());
    }

    if (first_timeout.count() == 0) {
      break;
    }
  }

  return frames;
}

std::vector<SocketCanTransport::StampedFrame> SocketCanTransport::receive_available_stamped(
  const std::chrono::milliseconds first_timeout, const size_t max_frames)
{
  using namespace std::chrono;
  std::vector<StampedFrame> frames;
  std::lock_guard<std::mutex> lock(io_mutex_);
  const auto deadline = steady_clock::now() + first_timeout;
  for (size_t i = 0; i < max_frames; ++i) {
    const auto remaining = deadline - steady_clock::now();
    if (first_timeout.count() > 0 && remaining <= steady_clock::duration::zero()) {
      break;
    }
    if (!wait_readable(first_timeout.count() ? ceil<milliseconds>(remaining) : milliseconds(0))) {
      break;
    }
    std::optional<steady_clock::time_point> stamp;
    const auto frame = read_frame_unlocked(nullptr, &stamp);
    if (stamp && frame.size) {
      frames.push_back({frame, *stamp});
    }
  }
  return frames;
}

bool SocketCanTransport::wait_readable(const std::chrono::milliseconds timeout) const
{
  struct pollfd pfd {};
  pfd.fd = socket_fd_;
  pfd.events = POLLIN;

  const int timeout_ms =
    timeout.count() > static_cast<long long>(std::numeric_limits<int>::max()) ?
    std::numeric_limits<int>::max() :
    static_cast<int>(timeout.count());

  const int rc = ::poll(&pfd, 1, timeout_ms);
  if (rc < 0) {
    throw std::runtime_error(
            "poll() failed on " + interface_name_ + ": " + std::strerror(errno));
  }

  return rc > 0 && (pfd.revents & POLLIN) != 0;
}

CanFrame SocketCanTransport::read_frame_unlocked(
  const std::chrono::system_clock::time_point * not_before,
  std::optional<std::chrono::steady_clock::time_point> * rx_stamp) const
{
  struct canfd_frame native {};
  ssize_t bytes_read;
  if (not_before || rx_stamp) {
    alignas(cmsghdr) unsigned char control[CMSG_SPACE(sizeof(timespec))] {};
    struct iovec iov {&native, sizeof(native)};
    struct msghdr msg {};
    msg.msg_iov = &iov;
    msg.msg_iovlen = 1;
    msg.msg_control = control;
    msg.msg_controllen = sizeof(control);
    bytes_read = ::recvmsg(socket_fd_, &msg, MSG_DONTWAIT);
    if (bytes_read >= 0) {
      if (rx_stamp) {
        const auto rx = detail::kernel_rx_time(msg);
        if (!rx) {
          return {};
        }
        using namespace std::chrono;
        const auto before = steady_clock::now();
        const auto wall = duration_cast<nanoseconds>(system_clock::now().time_since_epoch());
        *rx_stamp = rx_clock_.convert(*rx, before, wall, steady_clock::now());
        if (!*rx_stamp) {
          return {};
        }
      } else {
        if (msg.msg_flags & (MSG_TRUNC | MSG_CTRUNC)) {
          return {};
        }
        bool fresh = false;
        for (auto * c = CMSG_FIRSTHDR(&msg); c; c = CMSG_NXTHDR(&msg, c)) {
          if (c->cmsg_level == SOL_SOCKET && c->cmsg_type == SCM_TIMESTAMPNS &&
            c->cmsg_len >= CMSG_LEN(sizeof(timespec)))
          {
            timespec ts {};
            std::memcpy(&ts, CMSG_DATA(c), sizeof(ts));
            const auto rx = std::chrono::seconds(ts.tv_sec) + std::chrono::nanoseconds(ts.tv_nsec);
            fresh = rx >= not_before->time_since_epoch();
            break;
          }
        }
        if (!fresh) {
          return {};
        }
      }
    }
  } else {
    bytes_read = ::read(socket_fd_, &native, sizeof(native));
  }
  if (bytes_read < 0) {
    throw std::runtime_error(
            "Failed to read CAN frame on " + interface_name_ + ": " + std::strerror(errno));
  }

  if ((bytes_read != CAN_MTU && bytes_read != CANFD_MTU) ||
    native.len > (bytes_read == CAN_MTU ? CAN_MAX_DLEN : CANFD_MAX_DLEN) ||
    (native.can_id & (CAN_RTR_FLAG | CAN_ERR_FLAG)))
  {
    return {};
  }
  CanFrame frame;
  frame.arbitration_id = native.can_id & CAN_EFF_MASK;
  frame.is_extended_id = (native.can_id & CAN_EFF_FLAG) != 0;
  frame.is_fd = bytes_read == static_cast<ssize_t>(sizeof(struct canfd_frame));
  frame.bitrate_switch = frame.is_fd && (native.flags & CANFD_BRS) != 0;
  frame.size = native.len;
  std::copy(native.data, native.data + native.len, frame.data.begin());
  return frame;
}

}  // namespace jljwholebody_hardware::dm_motor
