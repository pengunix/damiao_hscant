/**
 * @file dm_motor.hpp
 * @brief 达妙（DM 系列）与灵足 DM 兼容模式（RS 系列）共用 CAN-MIT 协议驱动及零分配 SocketCAN 传输层。
 */
#ifndef DM_MOTOR_HPP
#define DM_MOTOR_HPP

#include <CanDriver.hpp>
#include "motor_base.hpp"

#include <array>
#include <atomic>
#include <cerrno>
#include <cstdint>
#include <cstring>
#include <initializer_list>
#include <linux/can.h>
#include <linux/can/error.h>
#include <memory>
#include <poll.h>
#include <string>
#include <thread>
#include <unistd.h>
#include <unordered_map>
#include <vector>

#define POS_MODE 0x100
#define SPEED_MODE 0x200
#define POSI_MODE 0x300
#define max_retries 20
#define retry_interval 50000

namespace motor {

#pragma pack(1)
/**
 * @brief CAN 接收帧结构（兼容旧协议定义）。
 */
typedef struct {
  uint8_t FrameHeader;
  uint8_t CMD;
  uint8_t canDataLen : 6;
  uint8_t canIde : 1;
  uint8_t canRtr : 1;
  uint32_t canId;
  uint8_t canData[8];
  uint8_t frameEnd;
} Can_Receive_Frame;

/**
 * @brief CAN 发送帧结构。
 */
typedef struct {
  uint8_t FrameHeader[2] = {0x55, 0xAA};
  uint8_t FrameLen = 0x1e;
  uint8_t CMD = 0x03;
  uint32_t sendTimes = 1;
  uint32_t timeInterval = 10;
  uint8_t IDType = 0;
  uint32_t canId = 0x01;
  uint8_t frameType = 0;
  uint8_t len = 0x08;
  uint8_t idAcc = 0;
  uint8_t dataAcc = 0;
  uint8_t data[8] = {0};
  uint8_t crc = 0;

  void modify(const Motor_id id, const uint8_t *send_data) noexcept {
    canId = id;
    std::memcpy(data, send_data, 8);
  }
} Can_Send_Frame;
#pragma pack()

/**
 * @brief 底层 CAN 帧收发抽象接口（便于与硬件解耦并在 CTest 中注入 Mock 传输）。
 */
class ICanTransport {
 public:
  virtual ~ICanTransport() = default;
  virtual bool send_frame(const struct can_frame &frame) noexcept = 0;
  virtual int wait_and_read_frame(struct can_frame &frame, int timeout_ms) noexcept = 0;
  virtual int read_frame_nonblocking(struct can_frame &frame) noexcept = 0;
  virtual const char *interface_name() const noexcept = 0;
};

/**
 * @brief 直接基于 sockcanpp::CanDriver 底层文件描述符的零分配 SocketCAN 传输实现。
 *
 * 通过直接调用 POSIX ::poll()、::read()、::write() 绕过 libsockcanpp 热路径中的
 * std::string 构造及堆分配互斥锁。
 */
class SocketCanTransport final : public ICanTransport {
 public:
  SocketCanTransport() noexcept = default;
  explicit SocketCanTransport(sockcanpp::CanDriver *driver) noexcept { attach(driver); }

  void attach(sockcanpp::CanDriver *driver) noexcept {
    if (driver == nullptr) {
      fd_ = -1;
      iface_name_[0] = '\0';
      return;
    }
    fd_ = driver->getSocketFd();
    const std::string iface = driver->getCanInterface();
    const size_t len = std::min(iface.size(), sizeof(iface_name_) - 1);
    std::memcpy(iface_name_, iface.data(), len);
    iface_name_[len] = '\0';
  }

  bool send_frame(const struct can_frame &frame) noexcept override {
    if (fd_ < 0) {
      return false;
    }
    for (;;) {
      const ssize_t n = ::write(fd_, &frame, sizeof(frame));
      if (n == static_cast<ssize_t>(sizeof(frame))) {
        return true;
      }
      if (n < 0 && errno == EINTR) {
        continue;
      }
      return false;
    }
  }

  int wait_and_read_frame(struct can_frame &frame, int timeout_ms) noexcept override {
    if (fd_ < 0) {
      return -1;
    }
    struct pollfd pfd {};
    pfd.fd = fd_;
    pfd.events = POLLIN;
    int rc = 0;
    do {
      rc = ::poll(&pfd, 1, timeout_ms);
    } while (rc == -1 && errno == EINTR);

    if (rc < 0) {
      return -1;
    }
    if (rc == 0 || (pfd.revents & POLLIN) == 0) {
      return 0;
    }
    return read_frame_nonblocking(frame);
  }

  int read_frame_nonblocking(struct can_frame &frame) noexcept override {
    if (fd_ < 0) {
      return -1;
    }
    for (;;) {
      const ssize_t n = ::read(fd_, &frame, sizeof(frame));
      if (n == static_cast<ssize_t>(sizeof(frame))) {
        return 1;
      }
      if (n < 0 && errno == EINTR) {
        continue;
      }
      if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
        return 0;
      }
      return -1;
    }
  }

  const char *interface_name() const noexcept override { return iface_name_; }

 private:
  int fd_{-1};
  char iface_name_[32]{};
};

/**
 * @brief 达妙（DM 系列）及兼容 CAN-MIT 协议的灵足（RS 系列）电机实时总线控制器。
 */
class DmMotorControl final : public IMotorBus {
 public:
  static constexpr size_t kMaxFastCanId = 2048;   ///< 标准 11 位 CAN ID 直接索引上限
  static constexpr size_t kMaxMotorsPerBus = 32;  ///< 单总线最大支持电机数

  explicit DmMotorControl(sockcanpp::CanDriver *hscant_handler,
                          int rt_priority = 75, int tx_cpu = -1, int rx_cpu = -1,
                          int64_t tx_pacing_ns = 200000);
  explicit DmMotorControl(ICanTransport *transport,
                          int rt_priority = 75, int tx_cpu = -1, int rx_cpu = -1,
                          int64_t tx_pacing_ns = 200000);
  ~DmMotorControl() override;

  void get_motor_data();
  void enable() override;
  void write();
  void read();
  void refresh_motor_status(const Motor &motor);
  void refresh_allmotor_status();
  void disable() override;
  void set_zero_position();
  void control_mit(Motor &DM_Motor, float kp, float kd, float q, float dq,
                   float tau) noexcept override;
  void control_pos_vel(Motor &DM_Motor, float pos, float vel) noexcept;
  void control_vel(Motor &DM_Motor, float vel) noexcept;
  void addMotor(std::initializer_list<std::shared_ptr<Motor>> Motor_list);
  void addMotor(const std::vector<std::shared_ptr<Motor>> &Motor_list) override;
  static void changeMotorLimit(Motor &DM_Motor, float P_MAX, float Q_MAX,
                               float T_MAX);

  uint64_t tx_dropped_count() const noexcept override { return tx_dropped_.load(std::memory_order_relaxed); }
  uint64_t tx_error_count() const noexcept override { return tx_send_errors_.load(std::memory_order_relaxed); }
  uint64_t rx_error_count() const noexcept override { return rx_error_frames_.load(std::memory_order_relaxed); }
  uint64_t unknown_can_id_count() const noexcept { return unknown_can_id_.load(std::memory_order_relaxed); }
  uint64_t unknown_id_count() const noexcept override { return unknown_can_id_count(); }
  motor_rt::RtSetupResult tx_rt_result() const noexcept override { return tx_rt_result_; }
  motor_rt::RtSetupResult rx_rt_result() const noexcept override { return rx_rt_result_; }

 private:
  void start_threads();
  void control_cmd(Motor_id id, uint8_t cmd) noexcept;
  void update_motor();
  void process_rx_frame(const struct can_frame &frame) noexcept;
  void register_motor_fast(Motor *motor) noexcept;
  Motor *find_motor_fast(Motor_id id) const noexcept;

  static float uint8_to_float(const uint8_t data[4]) noexcept {
    uint32_t combined = (static_cast<uint32_t>(data[3]) << 24) |
                        (static_cast<uint32_t>(data[2]) << 16) |
                        (static_cast<uint32_t>(data[1]) << 8) |
                        static_cast<uint32_t>(data[0]);
    float result;
    std::memcpy(&result, &combined, sizeof(result));
    return result;
  }

  sockcanpp::CanDriver *hscant_handler_{nullptr};
  SocketCanTransport owned_transport_{};
  ICanTransport *transport_{nullptr};

  int rt_priority_{75};
  int tx_cpu_{-1};
  int rx_cpu_{-1};
  int64_t tx_pacing_ns_{200000};
  motor_rt::RtSetupResult tx_rt_result_{};
  motor_rt::RtSetupResult rx_rt_result_{};

  std::thread update_thread_;
  std::thread recv_thread_;
  std::atomic<bool> stop_update_thread_{false};

  std::unordered_map<Motor_id, std::shared_ptr<Motor>> motors_;
  std::array<std::atomic<Motor *>, kMaxFastCanId> fast_lookup_{};
  std::array<Motor *, kMaxMotorsPerBus> motor_list_{};
  std::atomic<size_t> motor_count_{0};

  FixedRingBuffer<Can_Send_Frame, 256> send_queue_;

  std::atomic<uint64_t> tx_dropped_{0};
  std::atomic<uint64_t> tx_send_errors_{0};
  std::atomic<uint64_t> rx_error_frames_{0};
  std::atomic<uint64_t> unknown_can_id_{0};

  std::unordered_map<Motor_id, ActData> act_data_;
};

using Motor_Control = DmMotorControl;

}  // namespace motor

#endif  // DM_MOTOR_HPP
