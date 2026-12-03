#ifndef MOTOR_H
#define MOTOR_H

#include <CanDriver.hpp>
#include "rt_utils.hpp"

#include <array>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <initializer_list>
#include <linux/can.h>
#include <linux/can/error.h>
#include <memory>
#include <poll.h>
#include <semaphore.h>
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

#ifdef USE_ROS
#include <rclcpp/rclcpp.hpp>
#define LOGD(...) RCLCPP_DEBUG(rclcpp::get_logger("motor"), __VA_ARGS__)
#define LOGI(...) RCLCPP_INFO(rclcpp::get_logger("motor"), __VA_ARGS__)
#define LOGW(...) RCLCPP_WARN(rclcpp::get_logger("motor"), __VA_ARGS__)
#define LOGE(...) RCLCPP_ERROR(rclcpp::get_logger("motor"), __VA_ARGS__)
#else
#include <cstdio>
#define LOGD(...) do { printf(__VA_ARGS__); printf("\n"); } while (0)
#define LOGI(...) do { printf(__VA_ARGS__); printf("\n"); } while (0)
#define LOGW(...) do { printf(__VA_ARGS__); printf("\n"); } while (0)
#define LOGE(...) do { printf(__VA_ARGS__); printf("\n"); } while (0)
#endif

namespace motor {

#pragma pack(1)
#define Motor_id uint32_t

/*!
 * @brief Motor Type 电机类型
 */
enum MotorType {
  DM4310,
  DM4310_48V,
  DM4340,
  DM4340_48V,
  DM6006,
  DM8006,
  DM8009,
  DM10010L,
  DM10010,
  DMH3510,
  DMH6215,
  DMG6220,
  RS00,
  RS01,
  RS02,
  RS03,
  RS04,
  RS05,
  RS06,
  Num_Of_Motor
};

typedef struct {
  uint8_t FrameHeader;
  uint8_t CMD;  // 命令 0x00: 心跳
  //     0x01: receive fail 0x11: receive success
  //     0x02: send fail 0x12: send success
  //     0x03: set baudrate fail 0x13: set baudrate success
  //     0xEE: communication error 此时格式段为错误码
  //     8: 超压 9: 欠压 A: 过流 B: MOS过温 C: 电机线圈过温 D: 通讯丢失 E: 过载
  uint8_t canDataLen : 6;  // 数据长度
  uint8_t canIde : 1;      // 0: 标准帧 1: 扩展帧
  uint8_t canRtr : 1;      // 0: 数据帧 1: 远程帧
  uint32_t canId;          // 电机反馈的ID
  uint8_t canData[8];
  uint8_t frameEnd;
} Can_Receive_Frame;

typedef struct {
  uint8_t FrameHeader[2] = {0x55, 0xAA};  // 帧头
  uint8_t FrameLen = 0x1e;                // 帧长
  uint8_t CMD = 0x03;  // 命令 1：转发CAN数据帧 2：PC与设备握手，设备反馈OK 3:
                       // 非反馈CAN转发，不反馈发送状态
  uint32_t sendTimes = 1;      // 发送次数
  uint32_t timeInterval = 10;  // 时间间隔
  uint8_t IDType = 0;          // ID类型 0：标准帧 1：扩展帧
  uint32_t canId = 0x01;       // CAN ID 使用电机ID作为CAN ID
  uint8_t frameType = 0;       // 帧类型 0： 数据帧 1：远程帧
  uint8_t len = 0x08;          // len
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

typedef struct {
  float Q_MAX;
  float DQ_MAX;
  float TAU_MAX;
  float KP_MAX;
  float KD_MAX;
} Limit_param;

extern Limit_param limit_param[Num_Of_Motor];

struct ActData {
  std::string name;
  MotorType motorType;
  int can_id;
  int mst_id;
  double pos, vel, effort;
  double cmd_pos, cmd_vel, cmd_effort;
  double kp, kd;
};

class Motor {
 private:
  Motor_id Master_id;
  Motor_id Slave_id;
  // Lock-free seqlock for tear-free (q, dq, tau) snapshots between RX and RT control threads.
  mutable std::atomic<uint32_t> state_seq_{0};
  std::atomic<float> state_q_{0.0f};
  std::atomic<float> state_dq_{0.0f};
  std::atomic<float> state_tau_{0.0f};
  Limit_param limit_param_{};
  MotorType motor_type_;

 public:
  Motor(MotorType motor_type, Motor_id Slave_id, Motor_id Master_id);

  void receive_data(float q, float dq, float tau) noexcept {
    const uint32_t s = state_seq_.load(std::memory_order_relaxed);
    state_seq_.store(s + 1, std::memory_order_release);
    state_q_.store(q, std::memory_order_relaxed);
    state_dq_.store(dq, std::memory_order_relaxed);
    state_tau_.store(tau, std::memory_order_relaxed);
    state_seq_.store(s + 2, std::memory_order_release);
  }

  void get_state(float &q, float &dq, float &tau) const noexcept {
    for (;;) {
      const uint32_t s1 = state_seq_.load(std::memory_order_acquire);
      if ((s1 & 1u) != 0u) {
        continue;
      }
      const float lq = state_q_.load(std::memory_order_relaxed);
      const float ldq = state_dq_.load(std::memory_order_relaxed);
      const float ltau = state_tau_.load(std::memory_order_relaxed);
      std::atomic_thread_fence(std::memory_order_acquire);
      const uint32_t s2 = state_seq_.load(std::memory_order_relaxed);
      if (s1 == s2) {
        q = lq;
        dq = ldq;
        tau = ltau;
        return;
      }
    }
  }

  MotorType GetMotorType() const noexcept { return this->motor_type_; }
  Motor_id GetMasterId() const noexcept { return this->Master_id; }
  Motor_id GetSlaveId() const noexcept { return this->Slave_id; }
  float Get_Position() const noexcept { return state_q_.load(std::memory_order_relaxed); }
  float Get_Velocity() const noexcept { return state_dq_.load(std::memory_order_relaxed); }
  float Get_tau() const noexcept { return state_tau_.load(std::memory_order_relaxed); }
  const Limit_param &get_limit_param() const noexcept { return limit_param_; }
};

// Zero-allocation lock-free bounded MPMC ring buffer with POSIX semaphore wakeup.
template <typename T, size_t Capacity = 256>
class FixedRingBuffer {
  static_assert((Capacity & (Capacity - 1)) == 0, "Capacity must be a power of 2");

 private:
  struct Cell {
    std::atomic<size_t> seq{0};
    T data{};
  };

  std::array<Cell, Capacity> buffer_{};
  std::atomic<size_t> enqueue_pos_{0};
  std::atomic<size_t> dequeue_pos_{0};
  std::atomic<bool> shutdown_{false};
  sem_t sem_{};

 public:
  FixedRingBuffer() noexcept {
    for (size_t i = 0; i < Capacity; ++i) {
      buffer_[i].seq.store(i, std::memory_order_relaxed);
    }
    sem_init(&sem_, 0, 0);
  }

  ~FixedRingBuffer() noexcept { sem_destroy(&sem_); }

  FixedRingBuffer(const FixedRingBuffer &) = delete;
  FixedRingBuffer &operator=(const FixedRingBuffer &) = delete;

  bool try_push(const T &value) noexcept {
    if (shutdown_.load(std::memory_order_acquire)) {
      return false;
    }

    Cell *cell = nullptr;
    size_t pos = enqueue_pos_.load(std::memory_order_relaxed);
    for (;;) {
      cell = &buffer_[pos & (Capacity - 1)];
      const size_t seq = cell->seq.load(std::memory_order_acquire);
      const intptr_t diff = static_cast<intptr_t>(seq) - static_cast<intptr_t>(pos);
      if (diff == 0) {
        if (enqueue_pos_.compare_exchange_weak(pos, pos + 1, std::memory_order_relaxed)) {
          break;
        }
      } else if (diff < 0) {
        return false;  // Full
      } else {
        pos = enqueue_pos_.load(std::memory_order_relaxed);
      }
    }

    cell->data = value;
    cell->seq.store(pos + 1, std::memory_order_release);
    sem_post(&sem_);
    return true;
  }

  bool try_pop(T &value) noexcept {
    Cell *cell = nullptr;
    size_t pos = dequeue_pos_.load(std::memory_order_relaxed);
    for (;;) {
      cell = &buffer_[pos & (Capacity - 1)];
      const size_t seq = cell->seq.load(std::memory_order_acquire);
      const intptr_t diff = static_cast<intptr_t>(seq) - static_cast<intptr_t>(pos + 1);
      if (diff == 0) {
        if (dequeue_pos_.compare_exchange_weak(pos, pos + 1, std::memory_order_relaxed)) {
          break;
        }
      } else if (diff < 0) {
        return false;  // Empty
      } else {
        pos = dequeue_pos_.load(std::memory_order_relaxed);
      }
    }

    value = cell->data;
    cell->seq.store(pos + Capacity, std::memory_order_release);
    return true;
  }

  bool pop_wait(T &value, int timeout_ms) noexcept {
    if (try_pop(value)) {
      return true;
    }
    if (shutdown_.load(std::memory_order_acquire)) {
      return false;
    }

    struct timespec abs_ts {};
    clock_gettime(CLOCK_MONOTONIC, &abs_ts);
    motor_rt::timespec_add_ns(abs_ts, static_cast<int64_t>(timeout_ms) * 1000000LL);

    for (;;) {
      if (shutdown_.load(std::memory_order_acquire)) {
        return try_pop(value);
      }
      int rc = 0;
      do {
        rc = sem_clockwait(&sem_, CLOCK_MONOTONIC, &abs_ts);
      } while (rc == -1 && errno == EINTR);

      if (try_pop(value)) {
        return true;
      }
      if (rc == -1 && errno == ETIMEDOUT) {
        return false;
      }
    }
  }

  bool empty() const noexcept {
    const size_t enq = enqueue_pos_.load(std::memory_order_acquire);
    const size_t deq = dequeue_pos_.load(std::memory_order_acquire);
    return enq == deq;
  }

  size_t size() const noexcept {
    const size_t enq = enqueue_pos_.load(std::memory_order_acquire);
    const size_t deq = dequeue_pos_.load(std::memory_order_acquire);
    return (enq >= deq) ? (enq - deq) : 0;
  }

  void shutdown() noexcept {
    shutdown_.store(true, std::memory_order_release);
    sem_post(&sem_);
  }

  bool is_shutdown() const noexcept {
    return shutdown_.load(std::memory_order_acquire);
  }
};

// Abstract low-level CAN frame transport so RT path avoids libsockcanpp heap allocations
// and remains unit-testable without physical CAN hardware.
class ICanTransport {
 public:
  virtual ~ICanTransport() = default;
  virtual bool send_frame(const struct can_frame &frame) noexcept = 0;
  virtual int wait_and_read_frame(struct can_frame &frame, int timeout_ms) noexcept = 0;
  virtual int read_frame_nonblocking(struct can_frame &frame) noexcept = 0;
  virtual const char *interface_name() const noexcept = 0;
};

// Direct SocketCAN transport using the fd owned by sockcanpp::CanDriver.
// Zero heap allocations, zero exceptions, zero std::string on TX/RX paths.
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

class Motor_Control {
 public:
  static constexpr size_t kMaxFastCanId = 2048;
  static constexpr size_t kMaxMotorsPerBus = 32;

  explicit Motor_Control(sockcanpp::CanDriver *hscant_handler,
                         int rt_priority = 75, int tx_cpu = -1, int rx_cpu = -1);
  explicit Motor_Control(ICanTransport *transport,
                         int rt_priority = 75, int tx_cpu = -1, int rx_cpu = -1);
  ~Motor_Control();

  void get_motor_data();
  void enable();
  void write();
  void read();
  void refresh_motor_status(const Motor &motor);
  void refresh_allmotor_status();
  void disable();
  void set_zero_position();
  void control_mit(Motor &DM_Motor, float kp, float kd, float q, float dq,
                   float tau) noexcept;
  void control_pos_vel(Motor &DM_Motor, float pos, float vel) noexcept;
  void control_vel(Motor &DM_Motor, float vel) noexcept;
  void addMotor(std::initializer_list<std::shared_ptr<Motor>> Motor_list);
  void addMotor(const std::vector<std::shared_ptr<Motor>> &Motor_list);
  static void changeMotorLimit(Motor &DM_Motor, float P_MAX, float Q_MAX,
                               float T_MAX);

  uint64_t tx_dropped_count() const noexcept { return tx_dropped_.load(std::memory_order_relaxed); }
  uint64_t tx_error_count() const noexcept { return tx_send_errors_.load(std::memory_order_relaxed); }
  uint64_t rx_error_count() const noexcept { return rx_error_frames_.load(std::memory_order_relaxed); }
  uint64_t unknown_can_id_count() const noexcept { return unknown_can_id_.load(std::memory_order_relaxed); }
  motor_rt::RtSetupResult tx_rt_result() const noexcept { return tx_rt_result_; }
  motor_rt::RtSetupResult rx_rt_result() const noexcept { return rx_rt_result_; }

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

}  // namespace motor

#endif
