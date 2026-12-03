/**
 * @file rt_utils.hpp
 * @brief 实时线程调度、内存锁定、无锁三缓冲与抖动统计工具集。
 */
#ifndef RT_UTILS_HPP
#define RT_UTILS_HPP

#include <algorithm>
#include <array>
#include <atomic>
#include <cerrno>
#include <cstdint>
#include <cstring>
#include <ctime>
#include <malloc.h>
#include <pthread.h>
#include <sched.h>
#include <sys/mman.h>
#include <unistd.h>

namespace motor_rt {

/**
 * @brief 实时线程配置参数。
 */
struct RtThreadConfig {
  const char* name = "rt_thread";  ///< 线程名称（最多 15 字符）
  int policy = SCHED_FIFO;         ///< 调度策略（默认 SCHED_FIFO）
  int priority = 80;               ///< 实时优先级（1~99）
  int cpu_core = -1;               ///< 绑定的 CPU 核心编号（-1 表示不绑核）
};

/**
 * @brief 实时线程与内存锁定的配置结果。
 */
struct RtSetupResult {
  bool mlock_ok = false;            ///< mlockall 是否成功
  int mlock_errno = 0;              ///< mlockall 失败时的 errno
  bool sched_ok = false;            ///< 调度策略设置是否成功
  int sched_errno = 0;              ///< 调度策略设置失败时的错误码
  int active_policy = SCHED_OTHER;  ///< 当前实际生效的调度策略
  int active_priority = 0;          ///< 当前实际生效的优先级
  bool affinity_ok = false;         ///< CPU 亲和性是否设置成功
};

/**
 * @brief 预触碰当前线程 64 KiB 栈页，避免实时循环期间发生栈缺页异常。
 */
inline void prefault_stack() noexcept {
  constexpr size_t kPrefaultBytes = 64 * 1024;
  constexpr size_t kPageSize = 4096;
  volatile uint8_t buf[kPrefaultBytes];
  for (size_t i = 0; i < kPrefaultBytes; i += kPageSize) {
    buf[i] = 0;
  }
  buf[kPrefaultBytes - 1] = 0;
}

/**
 * @brief 配置进程级实时内存策略（禁用堆收缩与动态 mmap，并调用 mlockall 锁定物理内存）。
 * @param mlock_errno_out 可选输出参数，失败时返回 errno。
 * @return true 内存锁定成功；false 内存锁定失败。
 */
inline bool configure_process_rt_memory(int* mlock_errno_out = nullptr) noexcept {
  mallopt(M_MMAP_MAX, 0);
  mallopt(M_TRIM_THRESHOLD, -1);

  if (mlockall(MCL_CURRENT | MCL_FUTURE) == 0) {
    if (mlock_errno_out) {
      *mlock_errno_out = 0;
    }
    return true;
  }
  if (mlock_errno_out) {
    *mlock_errno_out = errno;
  }
  return false;
}

/**
 * @brief 获取当前系统在线 CPU 核心数。
 * @return 在线 CPU 核心数量。
 */
inline int get_online_cpu_count() noexcept {
  long n = sysconf(_SC_NPROCESSORS_ONLN);
  return (n > 0) ? static_cast<int>(n) : 1;
}

/**
 * @brief 将当前线程绑定到单个指定 CPU 核心。
 * @param cpu_core 目标 CPU 核心索引。
 * @return true 绑定成功；false 参数无效或绑定失败。
 */
inline bool pin_thread_to_core(int cpu_core) noexcept {
  if (cpu_core < 0 || cpu_core >= get_online_cpu_count()) {
    return false;
  }
  cpu_set_t cpuset;
  CPU_ZERO(&cpuset);
  CPU_SET(cpu_core, &cpuset);
  return pthread_setaffinity_np(pthread_self(), sizeof(cpu_set_t), &cpuset) == 0;
}

/**
 * @brief 将当前线程绑定到连续的 CPU 核心区间（例如 big.LITTLE 架构下的小核簇）。
 * @param first_core 起始 CPU 核心索引（含）。
 * @param last_core_inclusive 结束 CPU 核心索引（含）。
 * @return true 绑定成功；false 参数无效或绑定失败。
 */
inline bool pin_thread_to_core_range(int first_core, int last_core_inclusive) noexcept {
  const int ncpu = get_online_cpu_count();
  if (first_core < 0 || first_core >= ncpu) {
    return false;
  }
  const int hi = std::min(last_core_inclusive, ncpu - 1);
  if (hi < first_core) {
    return false;
  }
  cpu_set_t cpuset;
  CPU_ZERO(&cpuset);
  for (int c = first_core; c <= hi; ++c) {
    CPU_SET(c, &cpuset);
  }
  return pthread_setaffinity_np(pthread_self(), sizeof(cpu_set_t), &cpuset) == 0;
}

/**
 * @brief 为当前线程配置线程名、CPU 亲和性、栈预触碰以及 SCHED_FIFO 实时调度策略。
 * @param cfg 实时线程配置参数。
 * @return 实际配置状态及回读结果。
 */
inline RtSetupResult configure_thread_rt(const RtThreadConfig& cfg) noexcept {
  RtSetupResult res{};

  if (cfg.name != nullptr && cfg.name[0] != '\0') {
    char truncated[16];
    std::strncpy(truncated, cfg.name, sizeof(truncated) - 1);
    truncated[sizeof(truncated) - 1] = '\0';
    pthread_setname_np(pthread_self(), truncated);
  }

  if (cfg.cpu_core >= 0) {
    res.affinity_ok = pin_thread_to_core(cfg.cpu_core);
  }

  prefault_stack();

  const int min_prio = sched_get_priority_min(cfg.policy);
  const int max_prio = sched_get_priority_max(cfg.policy);
  int target_prio = cfg.priority;
  if (min_prio >= 0 && max_prio >= 0) {
    target_prio = std::clamp(target_prio, min_prio, max_prio);
  }

  struct sched_param sp {};
  sp.sched_priority = target_prio;
  const int rc = pthread_setschedparam(pthread_self(), cfg.policy, &sp);
  if (rc == 0) {
    res.sched_ok = true;
    res.sched_errno = 0;
  } else {
    res.sched_ok = false;
    res.sched_errno = rc;
  }

  int actual_policy = SCHED_OTHER;
  struct sched_param actual_sp {};
  if (pthread_getschedparam(pthread_self(), &actual_policy, &actual_sp) == 0) {
    res.active_policy = actual_policy;
    res.active_priority = actual_sp.sched_priority;
  }
  return res;
}

/**
 * @brief 向 timespec 结构体安全累加纳秒偏移并归一化。
 * @param ts 待更新的时间戳。
 * @param ns 累加的纳秒数。
 */
inline void timespec_add_ns(struct timespec& ts, int64_t ns) noexcept {
  constexpr int64_t kNsPerSec = 1000000000LL;
  ts.tv_nsec += ns;
  while (ts.tv_nsec >= kNsPerSec) {
    ts.tv_nsec -= kNsPerSec;
    ts.tv_sec += 1;
  }
  while (ts.tv_nsec < 0) {
    ts.tv_nsec += kNsPerSec;
    ts.tv_sec -= 1;
  }
}

/**
 * @brief 计算两个 timespec 时间戳之差 (a - b)，单位为纳秒。
 * @param a 结束时间。
 * @param b 起始时间。
 * @return 时间差（纳秒）。
 */
inline int64_t timespec_diff_ns(const struct timespec& a, const struct timespec& b) noexcept {
  constexpr int64_t kNsPerSec = 1000000000LL;
  return (static_cast<int64_t>(a.tv_sec) - static_cast<int64_t>(b.tv_sec)) * kNsPerSec +
         (static_cast<int64_t>(a.tv_nsec) - static_cast<int64_t>(b.tv_nsec));
}

/**
 * @brief 基于 CLOCK_MONOTONIC 进行相对高精度休眠（自动处理 EINTR 中断）。
 * @param ns 休眠时长（纳秒）。
 */
inline void sleep_relative_ns(int64_t ns) noexcept {
  struct timespec req {};
  req.tv_sec = ns / 1000000000LL;
  req.tv_nsec = ns % 1000000000LL;
  while (clock_nanosleep(CLOCK_MONOTONIC, 0, &req, &req) == EINTR) {
  }
}

/**
 * @brief 单生产者单消费者无锁三缓冲（零动态内存分配、零互斥锁）。
 * @tparam T 缓冲数据类型（建议使用 POD 结构体）。
 */
template <typename T>
class LockFreeTripleBuffer {
 public:
  LockFreeTripleBuffer() noexcept = default;

  /**
   * @brief 写入最新一帧数据并原子发布（等待自由，不阻塞）。
   * @param value 待写入的数据。
   */
  void write(const T& value) noexcept {
    slots_[write_idx_] = value;
    const uint8_t prev =
        shared_idx_.exchange(static_cast<uint8_t>(write_idx_ | kDirtyBit), std::memory_order_acq_rel);
    write_idx_ = prev & kIndexMask;
  }

  /**
   * @brief 尝试读取最新已发布的数据帧。
   * @param out 读取输出缓冲区。
   * @return true 成功获取到新数据；false 自上次读取后无新数据。
   */
  bool try_read(T& out) noexcept {
    const uint8_t cur = shared_idx_.load(std::memory_order_acquire);
    if ((cur & kDirtyBit) == 0) {
      return false;
    }
    const uint8_t prev = shared_idx_.exchange(read_idx_, std::memory_order_acq_rel);
    read_idx_ = prev & kIndexMask;
    out = slots_[read_idx_];
    return true;
  }

  /**
   * @brief 获取当前读槽位数据的只读引用。
   * @return 当前读槽位常引用。
   */
  const T& current() const noexcept { return slots_[read_idx_]; }

 private:
  static constexpr uint8_t kDirtyBit = 0x80;
  static constexpr uint8_t kIndexMask = 0x03;

  std::array<T, 3> slots_{};
  std::atomic<uint8_t> shared_idx_{1};
  uint8_t write_idx_{0};
  uint8_t read_idx_{2};
};

/**
 * @brief 固定容量的实时唤醒抖动与周期执行耗时统计器（零动态内存分配）。
 * @tparam MaxSamples 最多记录的样本数，用于百分位数计算。
 */
template <size_t MaxSamples = 4096>
class JitterRecorder {
 public:
  /**
   * @brief 重置所有统计计数与采样缓存。
   */
  void reset() noexcept {
    count_ = 0;
    overrun_count_ = 0;
    min_abs_jitter_ns_ = INT64_MAX;
    max_abs_jitter_ns_ = 0;
    min_signed_jitter_ns_ = INT64_MAX;
    max_signed_jitter_ns_ = INT64_MIN;
    sum_abs_jitter_ns_ = 0;
    max_exec_ns_ = 0;
    sum_exec_ns_ = 0;
  }

  /**
   * @brief 记录单次控制周期的唤醒抖动与执行耗时。
   * @param signed_jitter_ns 实际唤醒时间与计划截止时间之差（纳秒）。
   * @param exec_ns 单次控制步与状态更新执行耗时（纳秒）。
   * @param period_ns 标称控制周期（纳秒），用于判定超时（overrun）。
   */
  void record(int64_t signed_jitter_ns, int64_t exec_ns, int64_t period_ns) noexcept {
    const int64_t abs_j = (signed_jitter_ns >= 0) ? signed_jitter_ns : -signed_jitter_ns;
    if (count_ < MaxSamples) {
      abs_samples_ns_[count_] = abs_j;
    }
    ++count_;
    if (abs_j < min_abs_jitter_ns_) min_abs_jitter_ns_ = abs_j;
    if (abs_j > max_abs_jitter_ns_) max_abs_jitter_ns_ = abs_j;
    if (signed_jitter_ns < min_signed_jitter_ns_) min_signed_jitter_ns_ = signed_jitter_ns;
    if (signed_jitter_ns > max_signed_jitter_ns_) max_signed_jitter_ns_ = signed_jitter_ns;
    sum_abs_jitter_ns_ += abs_j;
    if (exec_ns > max_exec_ns_) max_exec_ns_ = exec_ns;
    sum_exec_ns_ += exec_ns;
    if (signed_jitter_ns + exec_ns > period_ns) {
      ++overrun_count_;
    }
  }

  size_t count() const noexcept { return count_; }
  size_t overrun_count() const noexcept { return overrun_count_; }
  int64_t min_abs_jitter_ns() const noexcept { return count_ ? min_abs_jitter_ns_ : 0; }
  int64_t max_abs_jitter_ns() const noexcept { return max_abs_jitter_ns_; }
  int64_t min_signed_jitter_ns() const noexcept { return count_ ? min_signed_jitter_ns_ : 0; }
  int64_t max_signed_jitter_ns() const noexcept { return count_ ? max_signed_jitter_ns_ : 0; }
  double mean_abs_jitter_ns() const noexcept {
    return count_ ? static_cast<double>(sum_abs_jitter_ns_) / static_cast<double>(count_) : 0.0;
  }
  int64_t max_exec_ns() const noexcept { return max_exec_ns_; }
  double mean_exec_ns() const noexcept {
    return count_ ? static_cast<double>(sum_exec_ns_) / static_cast<double>(count_) : 0.0;
  }

  /**
   * @brief 计算绝对唤醒抖动的指定百分位数。
   * @param pct 百分位（0~100，例如 95.0、99.0）。
   * @return 对应百分位的抖动值（纳秒）。
   */
  int64_t percentile_abs_jitter_ns(double pct) const noexcept {
    const size_t n = std::min(count_, MaxSamples);
    if (n == 0) return 0;
    std::array<int64_t, MaxSamples> sorted;
    std::copy_n(abs_samples_ns_.begin(), n, sorted.begin());
    const size_t idx = std::min(
        n - 1, static_cast<size_t>((pct / 100.0) * static_cast<double>(n - 1)));
    std::nth_element(sorted.begin(), sorted.begin() + idx, sorted.begin() + n);
    return sorted[idx];
  }

 private:
  std::array<int64_t, MaxSamples> abs_samples_ns_{};
  size_t count_{0};
  size_t overrun_count_{0};
  int64_t min_abs_jitter_ns_{INT64_MAX};
  int64_t max_abs_jitter_ns_{0};
  int64_t min_signed_jitter_ns_{INT64_MAX};
  int64_t max_signed_jitter_ns_{INT64_MIN};
  int64_t sum_abs_jitter_ns_{0};
  int64_t max_exec_ns_{0};
  int64_t sum_exec_ns_{0};
};

}  // namespace motor_rt

#endif  // RT_UTILS_HPP
