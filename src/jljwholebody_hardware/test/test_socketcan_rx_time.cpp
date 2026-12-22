// Offline synthetic ancillary data, no CAN socket, ROS, or network setup.
#include "jljwholebody_hardware/socketcan_rx_time.hpp"

#include <cassert>
#include <iostream>

int main()
{
  using namespace std::chrono;
  using namespace jljwholebody_hardware::dm_motor::detail;
  alignas(cmsghdr) unsigned char storage[CMSG_SPACE(sizeof(timespec))] {};
  msghdr msg {};
  assert(!kernel_rx_time(msg));
  msg.msg_control = storage;
  msg.msg_controllen = sizeof(storage);
  auto * header = CMSG_FIRSTHDR(&msg);
  header->cmsg_level = SOL_SOCKET;
  header->cmsg_type = SCM_TIMESTAMPNS;
  auto write_ts = [&](timespec ts) {
      std::memcpy(CMSG_DATA(header), &ts, sizeof(ts));
    };
  write_ts({99, 990000000});
  for (auto size : {CMSG_LEN(sizeof(timespec)) - 1, sizeof(storage) + 1}) {
    header->cmsg_len = size;
    assert(!kernel_rx_time(msg));
  }
  header->cmsg_len = CMSG_LEN(sizeof(timespec));
  for (int flag : {MSG_TRUNC, MSG_CTRUNC}) {
    msg.msg_flags = flag;
    assert(!kernel_rx_time(msg));
  }
  msg.msg_flags = 0;
  const auto arrival = kernel_rx_time(msg);
  assert(arrival && *arrival == 100s - 10ms);
  write_ts({99, 1000000000});
  assert(!kernel_rx_time(msg));
  write_ts({-1, 0});
  assert(!kernel_rx_time(msg));
  const auto t = steady_clock::time_point(5s);
  for (auto jump : {-1s, 1s}) {
    RxClock clock;
    assert(clock.convert(*arrival, t, 100s, t + 1us) == t - 10ms);
    assert(clock.convert(*arrival - 1ns, t, 100s, t) == t - 10ms - 1ns);
    assert(!clock.convert(100s + 1ns, t, 100s, t));
    assert(!clock.convert(100s, t, 100s, t + 101us));
    assert(!clock.convert(100s + jump, t, 100s + jump, t));
    assert(!clock.convert(100s, t, 100s, t));
  }
  std::cout << "PASS offline SocketCAN timestamp parser, 10ms boundary and clock jumps\n";
}
