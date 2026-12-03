/**
 * @file motor_base.hpp
 * @brief 电机通用类型定义、无锁状态存储（SeqLock）、固定容量无锁环形队列及总线抽象接口。
 */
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

/**
 * @brief 支持的电机型号枚举。
 */
enum MotorType {
  DM4310,      ///< 达妙 DM4310
  DM4310_48V,  ///< 达妙 DM4310 48V
  DM4340,      ///< 达妙 DM4340
  DM4340_48V,  ///< 达妙 DM4340 48V
  DM6006,      ///< 达妙 DM6006
  DM8006,      ///< 达妙 DM8006
  DM8009,      ///< 达妙 DM8009
  DM10010L,    ///< 达妙 DM10010L
  DM10010,     ///< 达妙 DM10010
  DMH3510,     ///< 达妙 DMH3510
  DMH6215,     ///< 达妙 DMH6215
  DMG6220,     ///< 达妙 DMG6220
  RS00,        ///< 灵足 RS00
  RS01,        ///< 灵足 RS01
  RS02,        ///< 灵足 RS02
  RS03,        ///< 灵足 RS03
  RS04,        ///< 灵足 RS04
  RS05,        ///< 灵足 RS05
  RS06,        ///< 灵足 RS06
  IM6014,      ///< IM6014 / 宇树 RS485 协议电机
  Num_Of_Motor ///< 电机型号总数
};

/**
 * @brief 电机协议物理量限幅参数表项。
 */
typedef struct {
  float Q_MAX;    ///< 最大位置范围 (rad)
  float DQ_MAX;   ///< 最大角速度范围 (rad/s)
  float TAU_MAX;  ///< 最大转矩范围 (N·m)
  float KP_MAX;   ///< 最大位置刚度增益
  float KD_MAX;   ///< 最大速度阻尼增益
} Limit_param;

/** @brief 全局默认各型号电机限幅参数查找表。 */
extern Limit_param limit_param[Num_Of_Motor];

/**
 * @brief 集中式电机运行时数据结构（兼容旧版接口）。
 */
struct ActData {
  std::string name;
  MotorType motorType;
  int can_id;
  int mst_id;
  double pos, vel, effort;
  double cmd_pos, cmd_vel, cmd_effort;
  double kp, kd;
};

/**
 * @brief 单个关节电机对象，使用 SeqLock 无锁原子序列号保证跨线程状态读写一致性。
 */
class Motor {
 private:
  Motor_id Master_id;
  Motor_id Slave_id;
  mutable std::atomic<uint32_t> state_seq_{0};  ///< SeqLock 奇偶版本号
  std::atomic<float> state_q_{0.0f};            ///< 当前反馈位置 (rad)
  std::atomic<float> state_dq_{0.0f};           ///< 当前反馈速度 (rad/s)
  std::atomic<float> state_tau_{0.0f};          ///< 当前反馈转矩 (N·m)
  Limit_param limit_param_{};
  MotorType motor_type_;

 public:
  /**
   * @brief 构造电机对象。
   * @param motor_type 电机型号。
   * @param Slave_id 从站 ID（CAN 发送 ID 或 RS485 电机 ID）。
   * @param Master_id 主站反馈 ID（CAN 反馈 ID，RS485 可与 Slave_id 相同）。
   */
  Motor(MotorType motor_type, Motor_id Slave_id, Motor_id Master_id);

  /**
   * @brief 在接收线程中更新电机反馈状态（无锁、无撕裂）。
   * @param q 位置 (rad)。
   * @param dq 速度 (rad/s)。
   * @param tau 转矩 (N·m)。
   */
  void receive_data(float q, float dq, float tau) noexcept {
    const uint32_t s = state_seq_.load(std::memory_order_relaxed);
    state_seq_.store(s + 1, std::memory_order_release);
    state_q_.store(q, std::memory_order_relaxed);
    state_dq_.store(dq, std::memory_order_relaxed);
    state_tau_.store(tau, std::memory_order_relaxed);
    state_seq_.store(s + 2, std::memory_order_release);
  }

  /**
   * @brief 原子读取同一帧内一致的 (q, dq, tau) 状态快照（无锁、零分配）。
   * @param q 输出位置 (rad)。
   * @param dq 输出速度 (rad/s)。
   * @param tau 输出转矩 (N·m)。
   */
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

/**
 * @brief 零动态内存分配的有界 MPMC 无锁环形队列，结合 POSIX 信号量实现低延迟唤醒。
 * @tparam T 队列元素类型。
 * @tparam Capacity 队列容量（必须为 2 的幂）。
 */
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

  /**
   * @brief 非阻塞入队（零堆分配、无互斥锁）。
   * @param value 待入队元素。
   * @return true 入队成功；false 队列已满或已关闭。
   */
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

  /**
   * @brief 非阻塞出队。
   * @param value 出队元素输出引用。
   * @return true 出队成功；false 队列为空。
   */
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

  /**
   * @brief 带单调时钟超时的阻塞出队（使用 sem_clockwait）。
   * @param value 出队元素输出引用。
   * @param timeout_ms 超时时长（毫秒）。
   * @return true 成功出队；false 超时或队列已关闭。
   */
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

  /**
   * @brief 标记队列关闭并唤醒等待线程。
   */
  void shutdown() noexcept {
    shutdown_.store(true, std::memory_order_release);
    sem_post(&sem_);
  }

  bool is_shutdown() const noexcept {
    return shutdown_.load(std::memory_order_acquire);
  }
};

/**
 * @brief 统一电机通信总线抽象接口，屏蔽 CAN（达妙/灵足 MIT）与 RS485（宇树/IM6014）底层差异。
 */
class IMotorBus {
 public:
  virtual ~IMotorBus() = default;

  /** @brief 使能该总线上的全部电机。 */
  virtual void enable() = 0;

  /** @brief 失能/停机该总线上的全部电机。 */
  virtual void disable() = 0;

  /**
   * @brief 下发单电机 MIT 力位混合控制指令（非阻塞、零分配）。
   * @param motor 目标电机对象。
   * @param kp 位置比例增益。
   * @param kd 速度阻尼增益。
   * @param q 目标位置 (rad)。
   * @param dq 目标速度 (rad/s)。
   * @param tau 前馈力矩 (N·m)。
   */
  virtual void control_mit(Motor &motor, float kp, float kd, float q, float dq,
                           float tau) noexcept = 0;

  /**
   * @brief 向总线控制器注册一组电机。
   * @param motor_list 电机共享指针列表。
   */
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
