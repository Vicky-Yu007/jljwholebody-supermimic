#pragma once

#include <sys/socket.h>
#include <chrono>
#include <cstring>
#include <algorithm>
#include <optional>

namespace jljwholebody_hardware::dm_motor::detail
{

// SCM_TIMESTAMPNS refers to reception on this host interface. On a vcan
// bridge it does not identify when the actuator sampled its position.
inline std::optional<std::chrono::nanoseconds> kernel_rx_time(msghdr & msg)
{
  using namespace std::chrono;
  if ((msg.msg_flags & (MSG_CTRUNC | MSG_TRUNC)) || !msg.msg_control) {
    return {};
  }
  for (auto * c = CMSG_FIRSTHDR(&msg); c; c = CMSG_NXTHDR(&msg, c)) {
    const auto offset = reinterpret_cast<unsigned char *>(c) -
      static_cast<unsigned char *>(msg.msg_control);
    if (c->cmsg_len < CMSG_LEN(0) || c->cmsg_len > msg.msg_controllen - offset) {
      return {};
    }
    if (c->cmsg_level != SOL_SOCKET || c->cmsg_type != SCM_TIMESTAMPNS) {
      continue;
    }
    if (c->cmsg_len != CMSG_LEN(sizeof(timespec))) {
      return {};
    }
    timespec ts {};
    std::memcpy(&ts, CMSG_DATA(c), sizeof(ts));
    if (ts.tv_sec < 0 || ts.tv_nsec < 0 || ts.tv_nsec >= 1000000000 ||
      ts.tv_sec > (nanoseconds::max().count() - ts.tv_nsec) / 1000000000)
    {
      return {};
    }
    return seconds(ts.tv_sec) + nanoseconds(ts.tv_nsec);
  }
  return {};
}

// CLOCK_REALTIME and steady_clock have different epochs. Keep the older
// bound on reception. A discontinuity invalidates this stream until reopen,
// rather than re-dating packets queued before a wall-clock adjustment.
class RxClock
{
public:
  using Time = std::chrono::steady_clock::time_point;
  using Ns = std::chrono::nanoseconds;
  std::optional<Time> convert(Ns rx, Time before, Ns wall, Time after)
  {
    using namespace std::chrono;
    if (invalid_ || after < before || after - before > microseconds(100) ||
      wall <= Ns::zero() || rx <= Ns::zero() || before.time_since_epoch() <= Ns::zero())
    {
      return {};
    }
    const auto offset = wall - duration_cast<Ns>(before.time_since_epoch());
    if (!anchor_) {
      anchor_ = offset;
    }
    if (abs(offset - *anchor_) > microseconds(250)) {
      invalid_ = true;
      return {};
    }
    const auto age = wall - rx;
    if (age < Ns::zero() || age >= before.time_since_epoch()) {
      return {};
    }
    const auto bound = std::max(offset, *anchor_);
    if (rx <= bound) {
      return {};
    }
    return Time(duration_cast<Time::duration>(rx - bound));
  }

private:
  std::optional<Ns> anchor_;
  bool invalid_{false};
};

}  // namespace jljwholebody_hardware::dm_motor::detail
