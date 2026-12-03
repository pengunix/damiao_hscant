#ifndef MOTOR_CONTROL_SYSTEM_HPP
#define MOTOR_CONTROL_SYSTEM_HPP

#include "dm_motor.hpp"
#include "motor_base.hpp"
#include "rs_motor.hpp"
#include "rt_utils.hpp"
#include "unitree_motor.hpp"

#ifdef USE_ROS
#include "motor_ros/msg/command.hpp"
#include "motor_ros/msg/state.hpp"
#include <rclcpp/rclcpp.hpp>
#endif

#include <array>
#include <atomic>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <semaphore.h>
#include <string>
#include <vector>

namespace motor_app {

static constexpr size_t kMaxLegs = 8;
static constexpr size_t kMaxMotorsPerLeg = 8;
static constexpr size_t kMaxTotalMotors = 32;

struct MotorConfig {
  std::string name;
  motor::MotorType motor_type{motor::RS06};
  std::string protocol;  // optional: "dm_can", "rs_native", "unitree"
  uint8_t slave_id{0};
  uint8_t master_id{0};
};

struct LegConfig {
  std::string name;
  std::string can_port;
  std::string serial_port;
  std::string bus_type{"auto"};
  std::string protocol;
  int baudrate{6000000};
  int64_t tx_pacing_ns{300000};
  int64_t can_tx_pacing_ns{200000};
  int num_motors{0};
  std::vector<std::string> motor_names;
  std::vector<int> directions;
  int zero_position_indices{-1};
  int zero_position_offset{0};
};

struct MotorCommand {
  float q{0.0f};
  float dq{0.0f};
  float tau{0.0f};
  float kp{0.0f};
  float kd{0.0f};
};

struct CommandFrame {
  std::array<MotorCommand, kMaxTotalMotors> cmds{};
  size_t count{0};
};

struct StateFrame {
  std::array<double, kMaxTotalMotors> pos{};
  std::array<double, kMaxTotalMotors> vel{};
  std::array<double, kMaxTotalMotors> tau{};
  size_t count{0};
  uint64_t seq{0};
};

struct RuntimeMotorSlot {
  motor::IMotorBus* controller{nullptr};
  motor::Motor* motor_ptr{nullptr};
  int direction{1};
  float cmd_zero_offset{0.0f};
  float state_zero_offset{0.0f};
  float gear_ratio{1.0f};
  float inv_gear_ratio{1.0f};
  size_t flat_index{0};
};

struct RuntimeLeg {
  std::array<RuntimeMotorSlot, kMaxMotorsPerLeg> motors{};
  size_t num_motors{0};
};

struct RtLoopOptions {
  int64_t period_ns{5000000};  // Default 200 Hz (overridden from YAML control_rate)
  int rt_priority{80};
  int rt_cpu{-1};
  bool lock_memory{true};
  size_t max_iterations{0};
};

struct RtLoopReport {
  motor_rt::RtSetupResult rt_setup{};
  bool mlock_ok{false};
  int mlock_errno{0};
};

class MotorControlSystem {
 public:
  using TransportFactory =
      std::function<std::unique_ptr<motor::ICanTransport>(const std::string& can_port)>;
  using SerialTransportFactory =
      std::function<std::unique_ptr<motor::ISerialTransport>(const std::string& serial_port, int baudrate)>;

  MotorControlSystem();
  ~MotorControlSystem();

  MotorControlSystem(const MotorControlSystem&) = delete;
  MotorControlSystem& operator=(const MotorControlSystem&) = delete;

  bool loadConfiguration(const std::string& config_file);
  bool initialize(int can_rt_priority = 75, int tx_cpu = -1, int rx_cpu = -1,
                  TransportFactory transport_factory = nullptr,
                  SerialTransportFactory serial_factory = nullptr);

#ifdef USE_ROS
  void cmdCallback(const motor_ros::msg::Command::SharedPtr msg);
  bool waitAndPublishState(const rclcpp::Publisher<motor_ros::msg::State>::SharedPtr& pub,
                           int timeout_ms = 20);
  const motor_ros::msg::State& getMotorState() const noexcept { return motor_state_msg_; }
#endif

  void controlStep() noexcept;
  void updateState(bool notify_publisher = true) noexcept;

  RtLoopReport runRtLoop(const RtLoopOptions& opts,
                         std::atomic<bool>& stop_flag,
                         motor_rt::JitterRecorder<4096>& jitter_out) noexcept;

  void wakePublisher() noexcept;
  void shutdown();

  size_t totalMotors() const noexcept { return total_motors_; }
  size_t numLegs() const noexcept { return num_runtime_legs_; }
  double controlRateHz() const noexcept { return control_rate_hz_; }
  int64_t controlPeriodNs() const noexcept { return control_period_ns_; }
  const StateFrame& latestStateFrame() const noexcept { return latest_state_frame_; }

  void logDiagnostics() const;

 private:
  static motor::MotorType stringToMotorType(const std::string& type_str);
  static bool isRs485Motor(motor::MotorType type) noexcept;

  float zero_position_{1.5707963267948f};
  float calf_gear_ratio_{1.5f};
  double control_rate_hz_{200.0};
  int64_t control_period_ns_{5000000};
  int default_baudrate_{6000000};
  int64_t default_tx_pacing_ns_{300000};
  int64_t default_can_tx_pacing_ns_{200000};

  std::map<std::string, MotorConfig> motor_configs_;
  std::vector<std::string> leg_names_;
  std::map<std::string, LegConfig> leg_configs_;

  // Owned resources allocated once during initialize()
  std::vector<std::unique_ptr<sockcanpp::CanDriver>> owned_drivers_;
  std::vector<std::unique_ptr<motor::ICanTransport>> owned_transports_;
  std::vector<std::unique_ptr<motor::ISerialTransport>> owned_serial_transports_;
  std::vector<std::unique_ptr<motor::IMotorBus>> owned_controllers_;
  std::vector<std::shared_ptr<motor::Motor>> owned_motors_;

  // Flat contiguous runtime arrays for zero-allocation RT loop
  std::array<RuntimeLeg, kMaxLegs> runtime_legs_{};
  size_t num_runtime_legs_{0};
  size_t total_motors_{0};

  // Lock-free command & state handoff
  motor_rt::LockFreeTripleBuffer<CommandFrame> cmd_buffer_{};
  CommandFrame active_cmds_{};

  motor_rt::LockFreeTripleBuffer<StateFrame> state_buffer_{};
  StateFrame latest_state_frame_{};
  StateFrame pub_state_frame_{};
  sem_t state_sem_{};
  bool sem_initialized_{false};

#ifdef USE_ROS
  motor_ros::msg::State motor_state_msg_;
#endif
};

}  // namespace motor_app

#endif  // MOTOR_CONTROL_SYSTEM_HPP
