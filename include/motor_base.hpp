#ifndef MOTOR_BASE_HPP
#define MOTOR_BASE_HPP

#include "rt_utils.hpp"

#include <array>
#include <atomic>
#include <cerrno>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <memory>
#include <semaphore.h>
#include <string>
#include <vector>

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

#define Motor_id uint32_t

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
  IM6014,
  Num_Of_Motor
};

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
        return false;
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
        return false;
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

// Uniform bus controller interface implemented by CAN (DM/RS) and RS485 (Unitree/IM6014).
class IMotorBus {
 public:
  virtual ~IMotorBus() = default;
  virtual void enable() = 0;
  virtual void disable() = 0;
  virtual void control_mit(Motor &motor, float kp, float kd, float q, float dq,
                           float tau) noexcept = 0;
  virtual void addMotor(const std::vector<std::shared_ptr<Motor>> &motor_list) = 0;

  virtual uint64_t tx_dropped_count() const noexcept = 0;
  virtual uint64_t tx_error_count() const noexcept = 0;
  virtual uint64_t rx_error_count() const noexcept = 0;
  virtual uint64_t unknown_id_count() const noexcept = 0;
  virtual motor_rt::RtSetupResult tx_rt_result() const noexcept = 0;
  virtual motor_rt::RtSetupResult rx_rt_result() const noexcept = 0;
};

}  // namespace motor

#endif  // MOTOR_BASE_HPP
