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

struct UnitreeFeedback {
  uint8_t motor_id{0};
  uint8_t mode{0};
  uint8_t timeout{0};
  int8_t temp_driver{0};
  uint8_t temp_winding{0};
  float voltage{0.0f};
  float torque{0.0f};
  float speed{0.0f};
  float position{0.0f};
  uint32_t error_code{0};
  uint8_t warning_code{0};
};

struct UnitreeTxPacket {
  std::array<uint8_t, 20> bytes{};
};

// Zero-allocation protocol codec for Unitree / IM6014 RS485 motors.
class UnitreeProtocol {
 public:
  static constexpr double kRatio = 38.0 / 3.0;
  static constexpr double kPi = 3.14159265358979323846;
  static constexpr size_t kTxPacketSize = 20;
  static constexpr size_t kRxPacketSize = 26;

  static void build_control_packet(uint8_t motor_id, uint8_t mode, bool timeout,
                                   float torque, float speed, float position,
                                   float kp, float kd,
                                   std::array<uint8_t, kTxPacketSize>& out) noexcept;

  static void build_clear_packet(uint8_t motor_id,
                                 std::array<uint8_t, kTxPacketSize>& out) noexcept;

  static void build_reset_packet(uint8_t motor_id,
                                 std::array<uint8_t, kTxPacketSize>& out) noexcept;

  static bool parse_feedback_packet(const uint8_t* data, size_t len,
                                    UnitreeFeedback& out) noexcept;

  static uint32_t calculate_crc32(const uint8_t* data, size_t len) noexcept;

 private:
  static const uint32_t kCrc32Table[256];
};

// Abstract Linux serial / RS485 transport for zero-allocation RT I/O and CTest mocking.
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

// Linux termios2 serial port transport supporting high baudrates (e.g., 6000000 bps)
// and ASYNC_LOW_LATENCY kernel buffering bypass.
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
  bool low_latency_enabled() const noexcept { return low_latency_enabled_; }

 private:
  int fd_{-1};
  char port_name_[64]{};
  bool low_latency_enabled_{false};
};

// Real-time zero-allocation RS485 bus controller for Unitree / IM6014 motors (1 serial port per leg).
class UnitreeMotorControl final : public IMotorBus {
 public:
  static constexpr size_t kMaxUnitreeId = 16;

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

  bool clear_fault(uint8_t motor_id) noexcept;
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
