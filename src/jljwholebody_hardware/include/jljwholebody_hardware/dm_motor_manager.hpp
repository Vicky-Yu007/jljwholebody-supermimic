#ifndef JLJWHOLEBODY_HARDWARE__DM_MOTOR_MANAGER_HPP_
#define JLJWHOLEBODY_HARDWARE__DM_MOTOR_MANAGER_HPP_

#include <array>
#include <chrono>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

#include "jljwholebody_hardware/dm_motor_driver.hpp"

namespace jljwholebody_hardware::dm_motor
{

class MotorManager
{
public:
  // Parse and validate the same motor map without constructing CAN transports.
  static std::vector<MotorConfig> inspect_config(const std::string & path)
  {
    MotorManager offline;
    offline.load_config(path);
    offline.validate_config();
    return offline.configs_;
  }
  explicit MotorManager(const std::string & config_path);

  const std::string & config_path() const;
  const std::vector<std::string> & motor_names() const;
  std::vector<MotorConfig> motor_configs() const;
  std::optional<MotorConfig> motor_config(const std::string & name) const;

  MotorCommandResult enable_motor(
    const std::string & name,
    std::chrono::milliseconds timeout = std::chrono::milliseconds(20));
  MotorCommandResult disable_motor(
    const std::string & name,
    std::chrono::milliseconds timeout = std::chrono::milliseconds(20));

  std::vector<MotorCommandResult> enable_all(
    std::chrono::milliseconds timeout = std::chrono::milliseconds(20));
  std::vector<MotorCommandResult> disable_all(
    std::chrono::milliseconds timeout = std::chrono::milliseconds(20));
  std::vector<MotorCommandResult> command_group_mit(
    const std::vector<NamedMitCommand> & commands,
    std::chrono::milliseconds timeout = std::chrono::milliseconds(20));
  std::vector<MotorCommandResult> transmit_group_mit(
    const std::vector<NamedMitCommand> & commands,
    std::chrono::milliseconds timeout = std::chrono::milliseconds(0));
  std::vector<MotorCommandResult> transmit_group_mit_unclamped(
    const std::vector<NamedMitCommand> & commands,
    std::chrono::milliseconds timeout = std::chrono::milliseconds(0));
  void transmit_group_mit_fast(const std::vector<NamedMitCommand> & commands);

  std::vector<MotorState> snapshot_states() const;
  bool poll_once(std::chrono::milliseconds timeout = std::chrono::milliseconds(0));

  // Only the stick controller opts into arrival-time measurement.
  bool poll_once_stamped(std::chrono::milliseconds timeout = std::chrono::milliseconds(0));

  // Opt in once before polling. Other controllers do not allocate or update counters.
  void enable_feedback_diagnostics();

  // Fault path only, on the same thread as poll_once. Counts frames delivered
  // to this manager, not driver startup queries or packets on the physical bus.
  std::string feedback_diagnostics(const std::string & name) const;

private:
  MotorManager() = default;
  struct InterfaceOptions
  {
    bool use_can_fd {true};
    bool bitrate_switch {true};
  };

  struct FeedbackMatch
  {
    std::string name;
    MotorState state;
  };

  struct FeedbackCounts
  {
    uint64_t seen = 0, accepted = 0, bus_at_last_accept = 0;
    // Reset on any decoded status, including disabled and fault statuses.
    uint64_t length = 0, extended = 0, low_id = 0, register_like = 0, other = 0;
    const char * last_reject = "none";
  };
  struct BusCounts
  {
    uint64_t accepted = 0;
    std::array<FeedbackCounts, 16> by_id {};
    void observe(const CanFrame & frame, bool decoded);
  };

  void load_config(const std::string & path);
  void validate_config() const;
  void open_transports();

  DmMotorDriver * find_driver(const std::string & name);
  const DmMotorDriver * find_driver(const std::string & name) const;
  std::optional<FeedbackMatch> handle_feedback_frame(
    const std::string & interface_name,
    const CanFrame & frame,
    std::optional<std::chrono::steady_clock::time_point> rx_stamp = std::nullopt);
  std::optional<FeedbackMatch> match_feedback_frame(
    const std::string & interface_name,
    const CanFrame & frame,
    std::optional<std::chrono::steady_clock::time_point> rx_stamp = std::nullopt);
  std::string route_key(const std::string & interface_name, uint8_t nibble) const;
  std::vector<MotorCommandResult> send_batch_and_collect(
    const std::vector<std::pair<DmMotorDriver *, CanFrame>> & batch,
    const std::string & action,
    std::optional<MotorStatus> expected_status,
    std::chrono::milliseconds timeout);
  MotorCommandResult build_result_from_feedback(
    const DmMotorDriver & driver,
    const std::string & action,
    std::optional<MotorStatus> expected_status,
    const std::optional<MotorState> & state) const;

  std::string config_path_;
  std::vector<std::string> motor_order_;
  std::vector<MotorConfig> configs_;
  std::unordered_map<std::string, InterfaceOptions> interface_options_;
  std::unordered_map<std::string, std::shared_ptr<SocketCanTransport>> transports_;
  std::unordered_map<std::string, std::unique_ptr<DmMotorDriver>> drivers_;
  std::unordered_map<std::string, DmMotorDriver *> feedback_routes_;
  std::unordered_map<std::string, BusCounts> feedback_counts_;
};

}  // namespace jljwholebody_hardware::dm_motor

#endif  // JLJWHOLEBODY_HARDWARE__DM_MOTOR_MANAGER_HPP_
