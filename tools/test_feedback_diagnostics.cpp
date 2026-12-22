// Link without socketcan_transport.cpp. This in-memory transport cannot open
// a socket and rejects every attempt to send or run a hardware transaction.
#include "jljwholebody_hardware/dm_motor_manager.hpp"

#include <algorithm>
#include <iostream>
#include <stdexcept>
#include <utility>

namespace dm = jljwholebody_hardware::dm_motor;
static std::unordered_map<std::string, std::vector<dm::CanFrame>> incoming;

static std::unordered_map<std::string, std::vector<dm::SocketCanTransport::StampedFrame>> timed;

namespace jljwholebody_hardware::dm_motor
{
std::vector<SocketCanTransport::StampedFrame> SocketCanTransport::receive_available_stamped(
  std::chrono::milliseconds, size_t)
{
  return std::exchange(timed[interface_name_], {});
}
SocketCanTransport::SocketCanTransport(const std::string & name)
: interface_name_(name) {}
SocketCanTransport::~SocketCanTransport() = default;

void SocketCanTransport::send(const CanFrame &)
{
  throw std::logic_error("unexpected transmission");
}

bool SocketCanTransport::receive_matching(
  const CanFrame *, std::chrono::milliseconds, const std::function<bool(const CanFrame &)> &)
{
  throw std::logic_error("unexpected request");
}

std::vector<CanFrame> SocketCanTransport::receive_available(std::chrono::milliseconds, size_t)
{
  return std::exchange(incoming[interface_name_], {});
}
}  // namespace jljwholebody_hardware::dm_motor

static void check(bool ok, const std::string & what)
{
  if (!ok) {
    throw std::runtime_error(what);
  }
}

int main(int argc, char ** argv)
{
  check(argc == 2, "expected motors_22000.yaml");
  dm::MotorManager manager(argv[1]);
  unsigned checked = 0;
  for (const auto & motor : manager.motor_configs()) {
    if (motor.name != "left_shoulder_yaw" && motor.name != "right_shoulder_yaw") continue;
    const auto & l = motor.limits;
    check(motor.model == "4340P" && motor.can_id == 3 && motor.master_id == 0x13 &&
      l.position_min == -12.5F && l.position_max == 12.5F &&
      l.velocity_min == -20.F && l.velocity_max == 20.F &&
      l.torque_min == -28.F && l.torque_max == 28.F &&
      l.kp_min == 0.F && l.kp_max == 500.F && l.kd_min == 0.F && l.kd_max == 5.F &&
      motor.max_output_torque == 28.F && motor.max_output_speed == 20.F, "4340P MIT ranges");
    ++checked;
  }
  check(checked == 2, "left and right shoulder yaw required");
  const auto left = [&]() {return manager.feedback_diagnostics("left_shoulder_yaw");};
  const auto expect = [&](const char * part) {
      const auto s = left();
      check(s.find(part) != std::string::npos, std::string("missing ") + part + " in " + s);
    };
  dm::CanFrame ok;
  ok.arbitration_id = 0x13;
  ok.size = 8;
  ok.data[0] = 0x13;
  expect("rx_diag=disabled");
  incoming["vcan0"] = {ok};
  check(manager.poll_once(), "default receiver preserves valid feedback");
  expect("rx_diag=disabled");
  manager.enable_feedback_diagnostics();
  check(manager.feedback_diagnostics("bad") == "rx_diag=unknown_motor", "unknown name");
  expect("rx_id=0x13, rx_seen=0, rx_decoded=0, rx_rejected=0");
  incoming["vcan0"] = {ok};
  check(manager.poll_once(), "initial valid frame");
  const auto first = manager.snapshot_states().at(0);
  check(first.name == "left_shoulder_yaw" && first.status == dm::MotorStatus::kEnabled, "identity");
  check(first.velocity == -20.F && first.torque == -28.F, "left 4340P negative full scale");
  auto peer = ok;
  peer.arbitration_id = 0x12;
  peer.data[0] = 0x12;
  incoming["vcan0"] = {peer, peer, peer};
  auto positive = ok;
  positive.data[3] = positive.data[4] = positive.data[5] = 0xff;
  incoming["vcan1"] = {ok, positive};
  check(manager.poll_once(), "peer frames");
  expect("rx_seen=1, rx_decoded=1, rx_rejected=0, rx_peers_decoded_since_last=3, rx_rejected_since_last=0 ");
  const auto both = manager.snapshot_states();
  check(std::any_of(both.begin(), both.end(), [](const auto & state) {
      return state.name == "right_shoulder_yaw" && state.velocity == 20.F && state.torque == 28.F;
    }), "right 4340P positive full scale");
  const auto right = manager.feedback_diagnostics("right_shoulder_yaw");
  check(right.find("rx_seen=2, rx_decoded=2") != std::string::npos, "isolate buses");
  auto empty = ok, short_frame = ok, oversized = ok, extended = ok, wrong = ok, reg = ok;
  empty.size = 0;
  short_frame.size = 6;
  oversized.size = 9;
  extended.is_extended_id = true;
  wrong.data[0] = 0x12;
  reg.data[0] = 0x03;
  reg.data[2] = 0x33;
  incoming["vcan0"] = {empty, short_frame, oversized, extended, wrong, reg};
  check(!manager.poll_once(), "malformed frames must not become valid");
  expect("rx_seen=7, rx_decoded=1, rx_rejected=6, rx_peers_decoded_since_last=3, rx_rejected_since_last=6 ");
  expect("length=3, extended=1, low_id=1, register_like=1, other=0, last_reject=register_like");
  check(right == manager.feedback_diagnostics("right_shoulder_yaw"), "opposite side unchanged");
  const auto states = manager.snapshot_states();
  const auto it = std::find_if(states.begin(), states.end(), [&](const auto & s) {
      return s.name == first.name;
    });
  check(it != states.end() && it->stamp == first.stamp, "bad input refreshed feedback");
  ok.size = 7;
  ok.is_fd = false;
  ok.data[0] = 0xA3;
  incoming["vcan0"] = {ok};
  check(manager.poll_once(), "fault feedback must reach the protective checks");
  expect("rx_seen=8, rx_decoded=2, rx_rejected=6, rx_peers_decoded_since_last=0, rx_rejected_since_last=0 ");
  expect("last_reject=none");
  const auto recovered = manager.snapshot_states();
  check(std::any_of(recovered.begin(), recovered.end(), [&](const auto & s) {
      return s.name == first.name && s.status == dm::MotorStatus::kOverCurrent;
    }), "fault status must remain intact");
  using namespace std::chrono;
  const auto rx = steady_clock::now()-milliseconds(12);
  check(!first.rx_stamp, "untimed poll must preserve original path");
  timed["vcan0"]={{ok,rx}};
  check(manager.poll_once_stamped(milliseconds(0)), "timestamped feedback");
  const auto get = [&]() {
    for (const auto &m : manager.snapshot_states()) if (m.name==first.name) return m;
    throw std::runtime_error("lost shoulder sample");
  };
  const auto packet=get();
  check(packet.rx_stamp==rx && packet.stamp-rx>=milliseconds(12) &&
        packet.status==dm::MotorStatus::kOverCurrent, "queued frame must retain fault and age");
  timed["vcan0"]={{ok,rx},{ok,rx-milliseconds(2)},{ok,rx+seconds(30)}};
  check(!manager.poll_once_stamped(milliseconds(0)) && get().stamp==packet.stamp,
    "duplicate, reordered or future timestamps must not refresh feedback");
  std::cout << "PASS feedback diagnostics: silent ID, same-bus peers, cross-bus ID, invalid frames, "
    "unchanged stale timestamps, decoded fault. Synthetic frames only.\n";
}
