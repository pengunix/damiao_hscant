/**
 * @file unitree_motor.hpp
 * @brief 宇树 / IM6014 RS485 串口协议编解码器、Linux termios2 串口传输层与实时总线控制器。
 */
#ifndef UNITREE_MOTOR_HPP
#define UNITREE_MOTOR_HPP

#include "motor_base.hpp"

#include <array>
#include <atomic>
#include <cstdint>
#include <memory>
#include <string>
#include <thread>
#include <vector>

namespace motor {

/**
 * @brief 宇树 / IM6014 RS485 电机 26 字节反馈包解码数据结构。
 */
struct UnitreeFeedback {
  uint8_t motor_id{0};      ///< 电机 ID (0~14)
  uint8_t mode{0};          ///< 工作模式 (0:停机, 1:FOC)
  uint8_t timeout{0};       ///< 超时保护状态 (0:正常, 1:超时)
  int8_t temp_driver{0};    ///< 驱动板温度 (°C)
  uint8_t temp_winding{0};  ///< 电机绕组温度 (°C)
  float voltage{0.0f};      ///< 母线电压 (V)
  float torque{0.0f};       ///< 反馈输出轴转矩 (N·m)
  float speed{0.0f};        ///< 反馈输出轴转速 (rad/s)
  float position{0.0f};     ///< 反馈输出轴位置 (rad)
  uint32_t error_code{0};   ///< 故障码位掩码
  uint8_t warning_code{0};  ///< 警告码位掩码
};

/**
 * @brief 固定长度 20 字节的 RS485 发送数据包。
 */
struct UnitreeTxPacket {
  std::array<uint8_t, 20> bytes{};
};

/**
 * @brief 零动态内存分配的宇树 / IM6014 RS485 协议编解码器。
 */
class UnitreeProtocol {
 public:
  static constexpr double kRatio = 38.0 / 3.0;  ///< 转子到输出端减速比
  static constexpr double kPi = 3.14159265358979323846;
  static constexpr size_t kTxPacketSize = 20;   ///< 下行控制包固定字节数
  static constexpr size_t kRxPacketSize = 26;   ///< 上行反馈包固定字节数

  /**
   * @brief 构建 20 字节 FOC/停机控制数据包（含 0xFE 0xEE 包头与 CRC32）。
   * @param motor_id 电机 ID (0~14)。
   * @param mode 工作模式 (0:停机, 1:FOC)。
   * @param timeout 是否开启通信超时保护。
   * @param torque 目标前馈转矩 (N·m)。
   * @param speed 目标速度 (rad/s)。
   * @param position 目标位置 (rad)。
   * @param kp 位置刚度增益。
   * @param kd 速度阻尼增益。
   * @param out 20 字节输出数组。
   */
  static void build_control_packet(uint8_t motor_id, uint8_t mode, bool timeout,
                                   float torque, float speed, float position,
                                   float kp, float kd,
                                   std::array<uint8_t, kTxPacketSize>& out) noexcept;

  /**
   * @brief 构建 20 字节清除故障指令包（mode=6）。
   */
  static void build_clear_packet(uint8_t motor_id,
                                 std::array<uint8_t, kTxPacketSize>& out) noexcept;

  /**
   * @brief 构建 20 字节电机复位指令包（mode=7）。
   */
  static void build_reset_packet(uint8_t motor_id,
                                 std::array<uint8_t, kTxPacketSize>& out) noexcept;

  /**
   * @brief 解析并校验 26 字节反馈数据包（校验 0xFC 0xEE 包头与 CRC32）。
   * @param data 原始接收字节指针。
   * @param len 数据长度（必须为 26）。
   * @param out 解析输出的物理量结构体。
   * @return true 校验与解析成功；false 包头或 CRC32 校验失败。
   */
  static bool parse_feedback_packet(const uint8_t* data, size_t len,
                                    UnitreeFeedback& out) noexcept;

  /**
   * @brief 使用查表法计算小端 4 字节对齐 CRC32 校验值。
   */
  static uint32_t calculate_crc32(const uint8_t* data, size_t len) noexcept;

 private:
  static const uint32_t kCrc32Table[256];
};

/**
 * @brief 底层 Linux 串口 / RS485 传输抽象接口（零分配，便于单元测试注入 Mock）。
 */
class ISerialTransport {
 public:
  virtual ~ISerialTransport() = default;
  virtual bool open(const char* port, int baudrate) noexcept = 0;
  virtual void close() noexcept = 0;
  virtual bool is_open() const noexcept = 0;
  virtual bool write_all(const uint8_t* data, size_t len) noexcept = 0;
  virtual int wait_and_read(uint8_t* buf, size_t max_len, int timeout_ms) noexcept = 0;
  virtual int read_nonblocking(uint8_t* buf, size_t max_len) noexcept = 0;
  virtual const char* port_name() const noexcept = 0;
};

/**
 * @brief 基于 Linux termios2（BOTHER）的串口传输实现，支持 6 Mbps 等高波特率及 ASYNC_LOW_LATENCY。
 */
class LinuxSerialTransport final : public ISerialTransport {
 public:
  LinuxSerialTransport() noexcept = default;
  ~LinuxSerialTransport() noexcept override;

  bool open(const char* port, int baudrate) noexcept override;
  void close() noexcept override;
  bool is_open() const noexcept override { return fd_ >= 0; }
  bool write_all(const uint8_t* data, size_t len) noexcept override;
  int wait_and_read(uint8_t* buf, size_t max_len, int timeout_ms) noexcept override;
  int read_nonblocking(uint8_t* buf, size_t max_len) noexcept override;
  const char* port_name() const noexcept override { return port_name_; }

  /** @brief 查询内核 ASYNC_LOW_LATENCY 标志是否设置成功。 */
  bool low_latency_enabled() const noexcept { return low_latency_enabled_; }

 private:
  int fd_{-1};
  char port_name_[64]{};
  bool low_latency_enabled_{false};
};

/**
 * @brief 宇树 / IM6014 RS485 实时总线控制器（每条腿对应一个独立串口，如 /dev/ttyUSB0~3）。
 */
class UnitreeMotorControl final : public IMotorBus {
 public:
  static constexpr size_t kMaxUnitreeId = 16;  ///< RS485 单总线支持的电机 ID 上限 (0~15)

  explicit UnitreeMotorControl(const std::string& port, int baudrate = 6000000,
                               int rt_priority = 75, int tx_cpu = -1, int rx_cpu = -1,
                               int64_t tx_pacing_ns = 300000);
  explicit UnitreeMotorControl(ISerialTransport* transport,
                               int rt_priority = 75, int tx_cpu = -1, int rx_cpu = -1,
                               int64_t tx_pacing_ns = 300000);
  ~UnitreeMotorControl() override;

  bool is_connected() const noexcept { return connected_; }

  void enable() override;
  void disable() override;
  void control_mit(Motor& motor, float kp, float kd, float q, float dq,
                   float tau) noexcept override;
  void addMotor(const std::vector<std::shared_ptr<Motor>>& motor_list) override;

  /** @brief 发送故障清除数据包。 */
  bool clear_fault(uint8_t motor_id) noexcept;

  /** @brief 发送电机复位数据包。 */
  bool reset_motor(uint8_t motor_id) noexcept;

  uint64_t tx_dropped_count() const noexcept override {
    return tx_dropped_.load(std::memory_order_relaxed);
  }
  uint64_t tx_error_count() const noexcept override {
    return tx_errors_.load(std::memory_order_relaxed);
  }
  uint64_t rx_error_count() const noexcept override {
    return rx_errors_.load(std::memory_order_relaxed);
  }
  uint64_t unknown_id_count() const noexcept override {
    return unknown_id_.load(std::memory_order_relaxed);
  }
  uint64_t rx_crc_error_count() const noexcept {
    return rx_crc_errors_.load(std::memory_order_relaxed);
  }
  motor_rt::RtSetupResult tx_rt_result() const noexcept override { return tx_rt_result_; }
  motor_rt::RtSetupResult rx_rt_result() const noexcept override { return rx_rt_result_; }

 private:
  void start_threads();
  void tx_loop();
  void rx_loop();
  void process_rx_buffer() noexcept;
  Motor* find_motor(uint8_t id) const noexcept;
  bool send_immediate(const std::array<uint8_t, UnitreeProtocol::kTxPacketSize>& pkt) noexcept;

  LinuxSerialTransport owned_transport_{};
  ISerialTransport* transport_{nullptr};
  bool connected_{false};

  int rt_priority_{75};
  int tx_cpu_{-1};
  int rx_cpu_{-1};
  int64_t tx_pacing_ns_{300000};
  motor_rt::RtSetupResult tx_rt_result_{};
  motor_rt::RtSetupResult rx_rt_result_{};

  std::thread tx_thread_;
  std::thread rx_thread_;
  std::atomic<bool> stop_threads_{false};

  std::vector<std::shared_ptr<Motor>> owned_motors_;
  std::array<std::atomic<Motor*>, kMaxUnitreeId> fast_lookup_{};
  std::array<Motor*, kMaxUnitreeId> motor_list_{};
  std::atomic<size_t> motor_count_{0};

  FixedRingBuffer<UnitreeTxPacket, 256> send_queue_;

  static constexpr size_t kRxBufCap = 512;
  std::array<uint8_t, kRxBufCap> rx_buf_{};
  size_t rx_len_{0};

  std::atomic<uint64_t> tx_dropped_{0};
  std::atomic<uint64_t> tx_errors_{0};
  std::atomic<uint64_t> rx_errors_{0};
  std::atomic<uint64_t> rx_crc_errors_{0};
  std::atomic<uint64_t> unknown_id_{0};
};

using IM6014Feedback = UnitreeFeedback;
using IM6014TxPacket = UnitreeTxPacket;
using IM6014Protocol = UnitreeProtocol;
using IM6014_Control = UnitreeMotorControl;

}  // namespace motor

#endif  // UNITREE_MOTOR_HPP
