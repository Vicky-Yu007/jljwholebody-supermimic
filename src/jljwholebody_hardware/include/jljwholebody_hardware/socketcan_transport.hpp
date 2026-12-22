#ifndef JLJWHOLEBODY_HARDWARE__SOCKETCAN_TRANSPORT_HPP_
#define JLJWHOLEBODY_HARDWARE__SOCKETCAN_TRANSPORT_HPP_

#include <chrono>
#include <functional>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "jljwholebody_hardware/dm_motor_types.hpp"
#include "jljwholebody_hardware/socketcan_rx_time.hpp"

namespace jljwholebody_hardware::dm_motor
{

class SocketCanTransport
{
public:
  explicit SocketCanTransport(const std::string & interface_name);
  ~SocketCanTransport();

  SocketCanTransport(const SocketCanTransport &) = delete;
  SocketCanTransport & operator=(const SocketCanTransport &) = delete;

  const std::string & interface_name() const;
  void send(const CanFrame & frame);
  // With a request, serialize the write and reply and exclude already queued frames.
  // The predicate runs under the interface lock and must not call back into the transport.
  bool receive_matching(
    const CanFrame * request, std::chrono::milliseconds timeout,
    const std::function<bool(const CanFrame &)> & matches);
  std::optional<CanFrame> receive(std::chrono::milliseconds timeout);
  std::vector<CanFrame> receive_available(
    std::chrono::milliseconds first_timeout,
    size_t max_frames = 128U);

  struct StampedFrame
  {
    CanFrame frame;
    std::chrono::steady_clock::time_point rx_stamp;
  };
  std::vector<StampedFrame> receive_available_stamped(
    std::chrono::milliseconds first_timeout, size_t max_frames = 128U);

private:
  void send_unlocked(const CanFrame & frame) const;
  bool wait_readable(std::chrono::milliseconds timeout) const;
  CanFrame read_frame_unlocked(
    const std::chrono::system_clock::time_point * not_before = nullptr,
    std::optional<std::chrono::steady_clock::time_point> * rx_stamp = nullptr) const;
  mutable detail::RxClock rx_clock_;

  int socket_fd_ {-1};
  std::string interface_name_;
  mutable std::mutex io_mutex_;
};

}  // namespace jljwholebody_hardware::dm_motor

#endif  // JLJWHOLEBODY_HARDWARE__SOCKETCAN_TRANSPORT_HPP_
