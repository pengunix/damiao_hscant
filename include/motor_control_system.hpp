/**
 * @file motor_control_system.hpp
 * @brief 混合总线实时电机控制系统，支持 CAN（DM/RS）与 RS485（Unitree/IM6014）、
 *        YAML 可调控制频率及 SCHED_FIFO 主控循环。
 */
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

static constexpr size_t kMaxLegs = 8;          ///< 最大支持腿部/总线组数量
static constexpr size_t kMaxMotorsPerLeg = 8;  ///< 单腿最大支持电机数量
static constexpr size_t kMaxTotalMotors = 32;  ///< 整机最大支持电机总数

/**
 * @brief YAML 中单个电机的静态配置参数。
 */
struct MotorConfig {
  std::string name;
  motor::MotorType motor_type{motor::RS06};
  std::string protocol;  ///< 可选协议覆盖："dm_can"、"rs_native"、"unitree"
  uint8_t slave_id{0};
  uint8_t master_id{0};
};

/**
 * @brief YAML 中单条腿的通信与映射配置参数。
 */
struct LegConfig {
  std::string name;
  std::string can_port;
  std::string serial_port;
  std::string bus_type{"auto"};
  std::string protocol;
  int baudrate{6000000};
  int64_t tx_pacing_ns{300000};      ///< RS485 半双工帧间隔（纳秒）
  int64_t can_tx_pacing_ns{200000};  ///< CAN 发送帧间隔（纳秒）
  int num_motors{0};
  std::vector<std::string> motor_names;
  std::vector<int> directions;
  int zero_position_indices{-1};
  int zero_position_offset{0};
};

/**
 * @brief 单电机的实时控制指令结构（POD，无堆分配）。
 */
struct MotorCommand {
  float q{0.0f};
  float dq{0.0f};
  float tau{0.0f};
  float kp{0.0f};
  float kd{0.0f};
};

/**
 * @brief 整机控制指令快照，用于无锁三缓冲跨线程传递。
 */
struct CommandFrame {
  std::array<MotorCommand, kMaxTotalMotors> cmds{};
  size_t count{0};
};

/**
 * @brief 整机电机状态快照，用于无锁三缓冲发布至 ROS 2 线程。
 */
struct StateFrame {
  std::array<double, kMaxTotalMotors> pos{};
  std::array<double, kMaxTotalMotors> vel{};
  std::array<double, kMaxTotalMotors> tau{};
  size_t count{0};
  uint64_t seq{0};
};

/**
 * @brief 扁平化预计算的运行时电机槽位（热路径直接按索引访问，零查找开销）。
 */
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

/**
 * @brief 扁平化的运行时腿部数据结构。
 */
struct RuntimeLeg {
  std::array<RuntimeMotorSlot, kMaxMotorsPerLeg> motors{};
  size_t num_motors{0};
};

/**
 * @brief 实时控制循环运行参数。
 */
struct RtLoopOptions {
  int64_t period_ns{5000000};  ///< 控制周期（纳秒），默认 200 Hz，可由 YAML control_rate 覆盖
  int rt_priority{80};         ///< 主循环 SCHED_FIFO 优先级
  int rt_cpu{-1};              ///< 主循环绑定的 CPU 核心
  bool lock_memory{true};      ///< 是否调用 mlockall 锁定内存
  size_t max_iterations{0};    ///< 最大循环次数（0 表示持续运行至停止信号）
};

/**
 * @brief 实时主循环启动诊断报告。
 */
struct RtLoopReport {
  motor_rt::RtSetupResult rt_setup{};
  bool mlock_ok{false};
  int mlock_errno{0};
};

/**
 * @brief 多总线实时电机控制系统，解耦非实时 ROS 2 通信与硬实时 SCHED_FIFO 控制循环。
 */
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

  /**
   * @brief 从 YAML 文件加载全局控制频率、电机参数及腿部映射配置。
   * @param config_file YAML 配置文件路径。
   * @return true 加载成功；false 文件读取或字段校验失败。
   */
  bool loadConfiguration(const std::string& config_file);

  /**
   * @brief 初始化所有 CAN/RS485 总线控制器、预分配扁平数组并使能全部电机。
   * @param can_rt_priority 总线收发线程的 SCHED_FIFO 优先级。
   * @param tx_cpu 发送线程绑定的 CPU 核心（-1 表示不绑核）。
   * @param rx_cpu 接收线程绑定的 CPU 核心（-1 表示不绑核）。
   * @param transport_factory 可选 CAN 传输工厂（用于单元测试注入 Mock）。
   * @param serial_factory 可选 RS485 串口传输工厂（用于单元测试注入 Mock）。
   * @return true 初始化成功；false 发生配置或总线打开错误。
   */
  bool initialize(int can_rt_priority = 75, int tx_cpu = -1, int rx_cpu = -1,
                  TransportFactory transport_factory = nullptr,
                  SerialTransportFactory serial_factory = nullptr);

#ifdef USE_ROS
  /**
   * @brief ROS 2 控制指令订阅回调（运行在非实时执行器线程，写入无锁三缓冲）。
   */
  void cmdCallback(const motor_ros::msg::Command::SharedPtr msg);

  /**
   * @brief 等待状态信号量并发布预分配的 State 消息（运行在非实时发布线程）。
   */
  bool waitAndPublishState(const rclcpp::Publisher<motor_ros::msg::State>::SharedPtr& pub,
                           int timeout_ms = 20);

  const motor_ros::msg::State& getMotorState() const noexcept { return motor_state_msg_; }
#endif

  /**
   * @brief 实时控制步：无锁读取最新指令并向各电机总线队列下发控制帧（零堆分配）。
   */
  void controlStep() noexcept;

  /**
   * @brief 实时状态采集：无锁读取电机反馈并更新状态三缓冲（零堆分配）。
   * @param notify_publisher 是否唤醒非实时 ROS 发布线程。
   */
  void updateState(bool notify_publisher = true) noexcept;

  /**
   * @brief 运行基于 CLOCK_MONOTONIC + TIMER_ABSTIME 的 SCHED_FIFO 主控制循环并统计唤醒抖动。
   * @param opts 实时循环配置参数。
   * @param stop_flag 外部停止原子标志。
   * @param jitter_out 抖动与执行时间统计记录器。
   * @return 实时调度与内存锁定初始化状态报告。
   */
  RtLoopReport runRtLoop(const RtLoopOptions& opts,
                         std::atomic<bool>& stop_flag,
                         motor_rt::JitterRecorder<4096>& jitter_out) noexcept;

  /** @brief 唤醒等待中的状态发布线程，用于安全退出。 */
  void wakePublisher() noexcept;

  /** @brief 失能全部电机并释放总线与线程资源。 */
  void shutdown();

  size_t totalMotors() const noexcept { return total_motors_; }
  size_t numLegs() const noexcept { return num_runtime_legs_; }
  double controlRateHz() const noexcept { return control_rate_hz_; }
  int64_t controlPeriodNs() const noexcept { return control_period_ns_; }
  const StateFrame& latestStateFrame() const noexcept { return latest_state_frame_; }

  /** @brief 输出各总线实时调度状态与收发错帧/丢帧统计。 */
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

  std::vector<std::unique_ptr<sockcanpp::CanDriver>> owned_drivers_;
  std::vector<std::unique_ptr<motor::ICanTransport>> owned_transports_;
  std::vector<std::unique_ptr<motor::ISerialTransport>> owned_serial_transports_;
  std::vector<std::unique_ptr<motor::IMotorBus>> owned_controllers_;
  std::vector<std::shared_ptr<motor::Motor>> owned_motors_;

  std::array<RuntimeLeg, kMaxLegs> runtime_legs_{};
  size_t num_runtime_legs_{0};
  size_t total_motors_{0};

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
