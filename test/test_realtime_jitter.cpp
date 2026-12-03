#include "motor_control_system.hpp"

#include <gtest/gtest.h>
#include <sys/resource.h>
#include <atomic>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <memory>
#include <string>
#include <thread>
#include <unistd.h>

// Linker --wrap hooks to verify zero dynamic memory allocation in the RT hot loop.
extern "C" {
void* __real_malloc(size_t size);
void* __real_calloc(size_t nmemb, size_t size);
void* __real_realloc(void* ptr, size_t size);
void __real_free(void* ptr);
}

namespace {

thread_local bool t_track_allocs = false;
thread_local uint64_t t_malloc_calls = 0;
thread_local uint64_t t_calloc_calls = 0;
thread_local uint64_t t_realloc_calls = 0;
thread_local uint64_t t_free_calls = 0;

struct AllocCounterGuard {
  AllocCounterGuard() noexcept {
    t_malloc_calls = 0;
    t_calloc_calls = 0;
    t_realloc_calls = 0;
    t_free_calls = 0;
    t_track_allocs = true;
  }
  ~AllocCounterGuard() noexcept { t_track_allocs = false; }
  uint64_t total_allocs() const noexcept {
    return t_malloc_calls + t_calloc_calls + t_realloc_calls;
  }
  uint64_t total_frees() const noexcept { return t_free_calls; }
};

}  // namespace

extern "C" {

void* __wrap_malloc(size_t size) {
  if (t_track_allocs) {
    ++t_malloc_calls;
  }
  return __real_malloc(size);
}

void* __wrap_calloc(size_t nmemb, size_t size) {
  if (t_track_allocs) {
    ++t_calloc_calls;
  }
  return __real_calloc(nmemb, size);
}

void* __wrap_realloc(void* ptr, size_t size) {
  if (t_track_allocs) {
    ++t_realloc_calls;
  }
  return __real_realloc(ptr, size);
}

void __wrap_free(void* ptr) {
  if (t_track_allocs && ptr != nullptr) {
    ++t_free_calls;
  }
  __real_free(ptr);
}

}  // extern "C"

namespace {

// Zero-allocation mock CAN transport simulating motor feedback frames.
class MockCanTransport final : public motor::ICanTransport {
 public:
  explicit MockCanTransport(std::string iface) : iface_(std::move(iface)) {}

  bool send_frame(const struct can_frame& frame) noexcept override {
    tx_count_.fetch_add(1, std::memory_order_relaxed);
    // Echo a simulated motor feedback frame when MIT/command frame is sent.
    if (frame.can_id >= 1 && frame.can_id <= 4) {
      last_master_id_.store(frame.can_id + 0x10u, std::memory_order_release);
      rx_pending_.store(true, std::memory_order_release);
    }
    return true;
  }

  int wait_and_read_frame(struct can_frame& frame, int timeout_ms) noexcept override {
    if (rx_pending_.exchange(false, std::memory_order_acq_rel)) {
      fill_feedback(frame, last_master_id_.load(std::memory_order_acquire));
      return 1;
    }
    motor_rt::sleep_relative_ns(static_cast<int64_t>(timeout_ms) * 1000000LL);
    return 0;
  }

  int read_frame_nonblocking(struct can_frame& frame) noexcept override {
    if (rx_pending_.exchange(false, std::memory_order_acq_rel)) {
      fill_feedback(frame, last_master_id_.load(std::memory_order_acquire));
      return 1;
    }
    return 0;
  }

  const char* interface_name() const noexcept override { return iface_.c_str(); }

  uint64_t tx_count() const noexcept { return tx_count_.load(std::memory_order_relaxed); }

 private:
  static void fill_feedback(struct can_frame& frame, uint32_t master_id) noexcept {
    frame.can_id = master_id;
    frame.can_dlc = 8;
    // Neutral midpoint raw values (0 rad, 0 rad/s, 0 Nm)
    frame.data[0] = static_cast<uint8_t>(master_id & 0xFFu);
    frame.data[1] = 0x80;
    frame.data[2] = 0x00;
    frame.data[3] = 0x80;
    frame.data[4] = 0x08;
    frame.data[5] = 0x00;
    frame.data[6] = 0x00;
    frame.data[7] = 0x00;
  }

  std::string iface_;
  std::atomic<uint64_t> tx_count_{0};
  std::atomic<uint32_t> last_master_id_{0x11};
  std::atomic<bool> rx_pending_{false};
};

std::string write_test_config_yaml() {
  const std::string path = "/tmp/motor_ros_rt_test_config.yaml";
  std::ofstream ofs(path);
  ofs << R"(global:
  zero_position: 1.5707963267948
  calf_gear_ratio: 1.5

motors:
  FL_M0: { motor_type: DM8006, slave_id: 0x01, master_id: 0x11 }
  FL_M1: { motor_type: DM8006, slave_id: 0x02, master_id: 0x12 }
  FL_M2: { motor_type: DM8006, slave_id: 0x03, master_id: 0x13 }
  FL_M3: { motor_type: DM8006, slave_id: 0x04, master_id: 0x14 }
  FR_M0: { motor_type: DM8006, slave_id: 0x01, master_id: 0x11 }
  FR_M1: { motor_type: DM8006, slave_id: 0x02, master_id: 0x12 }
  FR_M2: { motor_type: DM8006, slave_id: 0x03, master_id: 0x13 }
  FR_M3: { motor_type: DM8006, slave_id: 0x04, master_id: 0x14 }
  BL_M0: { motor_type: DM8006, slave_id: 0x01, master_id: 0x11 }
  BL_M1: { motor_type: DM8006, slave_id: 0x02, master_id: 0x12 }
  BL_M2: { motor_type: DM8006, slave_id: 0x03, master_id: 0x13 }
  BL_M3: { motor_type: DM8006, slave_id: 0x04, master_id: 0x14 }
  BR_M0: { motor_type: DM8006, slave_id: 0x01, master_id: 0x11 }
  BR_M1: { motor_type: DM8006, slave_id: 0x02, master_id: 0x12 }
  BR_M2: { motor_type: DM8006, slave_id: 0x03, master_id: 0x13 }
  BR_M3: { motor_type: DM8006, slave_id: 0x04, master_id: 0x14 }

legs:
  FL:
    name: "Front Left"
    can_port: "can0"
    motors: [FL_M0, FL_M1, FL_M2, FL_M3]
    directions: [1, 1, 1, -1]
    zero_position_indices: 2
    zero_position_offset: 1
  FR:
    name: "Front Right"
    can_port: "can1"
    motors: [FR_M0, FR_M1, FR_M2, FR_M3]
    directions: [1, -1, 1, -1]
    zero_position_indices: 2
    zero_position_offset: -1
  BL:
    name: "Back Left"
    can_port: "can2"
    motors: [BL_M0, BL_M1, BL_M2, BL_M3]
    directions: [-1, 1, 1, -1]
    zero_position_indices: 2
    zero_position_offset: 1
  BR:
    name: "Back Right"
    can_port: "can3"
    motors: [BR_M0, BR_M1, BR_M2, BR_M3]
    directions: [-1, -1, 1, -1]
    zero_position_indices: 2
    zero_position_offset: -1
)";
  return path;
}

}  // namespace

TEST(RealtimeMotorTest, ZeroDynamicAllocationInControlLoop) {
  const std::string cfg_path = write_test_config_yaml();
  motor_app::MotorControlSystem sys;
  ASSERT_TRUE(sys.loadConfiguration(cfg_path));
  ASSERT_TRUE(sys.initialize(75, -1, -1, [](const std::string& port) {
    return std::make_unique<MockCanTransport>(port);
  }));
  ASSERT_EQ(sys.totalMotors(), 16u);

  // Warmup once
  sys.controlStep();
  sys.updateState(true);

  {
    AllocCounterGuard guard;
    for (int i = 0; i < 500; ++i) {
      sys.controlStep();
      sys.updateState(true);
    }
    EXPECT_EQ(guard.total_allocs(), 0u)
        << "malloc=" << t_malloc_calls << ", calloc=" << t_calloc_calls
        << ", realloc=" << t_realloc_calls;
    EXPECT_EQ(guard.total_frees(), 0u) << "free=" << t_free_calls;
  }

  sys.shutdown();
}

TEST(RealtimeMotorTest, FifoSchedulingConfiguration) {
  std::thread t([]() {
    const auto res = motor_rt::configure_thread_rt({"rt_sched_test", SCHED_FIFO, 80, -1});
    struct rlimit rl {};
    const bool has_rt_priv =
        (geteuid() == 0) || (getrlimit(RLIMIT_RTPRIO, &rl) == 0 && rl.rlim_cur >= 80);

    if (has_rt_priv) {
      EXPECT_TRUE(res.sched_ok) << "errno=" << res.sched_errno;
      EXPECT_EQ(res.active_policy, SCHED_FIFO);
      EXPECT_EQ(res.active_priority, 80);
    } else {
      std::printf("[INFO] Unprivileged environment (RLIMIT_RTPRIO=0); "
                  "SCHED_FIFO returned errno=%d (expected EPERM=%d)\n",
                  res.sched_errno, EPERM);
      EXPECT_TRUE(res.sched_ok || res.sched_errno == EPERM);
    }
  });
  t.join();
}

TEST(RealtimeMotorTest, MainLoopJitter200Hz) {
  const std::string cfg_path = write_test_config_yaml();
  motor_app::MotorControlSystem sys;

  const int ncpu = motor_rt::get_online_cpu_count();
  const int rt_cpu = (ncpu >= 8) ? 4 : (ncpu >= 2 ? ncpu - 1 : -1);
  const int can_rx_cpu = (ncpu >= 8) ? 5 : rt_cpu;
  const int can_tx_cpu = (ncpu >= 8) ? 6 : rt_cpu;

  ASSERT_TRUE(sys.loadConfiguration(cfg_path));
  ASSERT_TRUE(sys.initialize(75, can_tx_cpu, can_rx_cpu, [](const std::string& port) {
    return std::make_unique<MockCanTransport>(port);
  }));

  std::atomic<bool> stop_flag{false};
  motor_app::RtLoopOptions opts{};
  opts.period_ns = 5000000;  // 200 Hz (5,000 us)
  opts.rt_priority = 80;
  opts.rt_cpu = rt_cpu;
  opts.lock_memory = true;
  opts.max_iterations = 1000;  // 5 seconds

  // Concurrent non-RT command writer thread to exercise lock-free TripleBuffer under load.
  std::thread cmd_writer([&sys, &stop_flag, ncpu]() {
    if (ncpu >= 8) {
      motor_rt::pin_thread_to_core_range(0, 3);
    }
    auto cmd_msg = std::make_shared<motor_ros::msg::Command>();
    cmd_msg->pos.resize(16, 0.1);
    cmd_msg->vel.resize(16, 0.0);
    cmd_msg->tau.resize(16, 0.0);
    cmd_msg->kp.resize(16, 10.0);
    cmd_msg->kd.resize(16, 1.0);
    uint64_t tick = 0;
    while (!stop_flag.load(std::memory_order_acquire)) {
      cmd_msg->pos[0] = 0.1 * static_cast<double>(tick % 10);
      sys.cmdCallback(cmd_msg);
      ++tick;
      motor_rt::sleep_relative_ns(5000000);
    }
  });

  motor_rt::JitterRecorder<4096> jitter;
  const auto report = sys.runRtLoop(opts, stop_flag, jitter);
  stop_flag.store(true, std::memory_order_release);
  cmd_writer.join();

  const double min_us = static_cast<double>(jitter.min_abs_jitter_ns()) / 1000.0;
  const double mean_us = jitter.mean_abs_jitter_ns() / 1000.0;
  const double p95_us = static_cast<double>(jitter.percentile_abs_jitter_ns(95.0)) / 1000.0;
  const double p99_us = static_cast<double>(jitter.percentile_abs_jitter_ns(99.0)) / 1000.0;
  const double max_us = static_cast<double>(jitter.max_abs_jitter_ns()) / 1000.0;
  const double mean_exec_us = jitter.mean_exec_ns() / 1000.0;
  const double max_exec_us = static_cast<double>(jitter.max_exec_ns()) / 1000.0;

  std::printf(
      "\n=== 200Hz Main Loop Jitter Report ===\n"
      "  Policy         : %s (prio=%d, sched_err=%d)\n"
      "  mlockall       : %s (err=%d)\n"
      "  RT CPU         : %d (online=%d)\n"
      "  Iterations     : %zu\n"
      "  Overruns (>5ms): %zu\n"
      "  Wakeup Jitter  : min=%.2f us, mean=%.2f us, p95=%.2f us, p99=%.2f us, max=%.2f us\n"
      "  Exec Time      : mean=%.2f us, max=%.2f us\n"
      "=====================================\n",
      report.rt_setup.active_policy == SCHED_FIFO ? "SCHED_FIFO" : "SCHED_OTHER",
      report.rt_setup.active_priority,
      report.rt_setup.sched_errno,
      report.mlock_ok ? "OK" : "FAILED",
      report.mlock_errno,
      rt_cpu, ncpu,
      jitter.count(),
      jitter.overrun_count(),
      min_us, mean_us, p95_us, p99_us, max_us,
      mean_exec_us, max_exec_us);

  EXPECT_EQ(jitter.count(), 1000u);
  EXPECT_EQ(jitter.overrun_count(), 0u);
  EXPECT_LT(max_exec_us, 500.0);

  if (report.rt_setup.active_policy == SCHED_FIFO) {
    EXPECT_LT(p99_us, 500.0);
    EXPECT_LT(max_us, 1000.0);
  } else {
    // Non-RT fallback still must stay well within 5ms period.
    EXPECT_LT(p99_us, 2000.0);
    EXPECT_LT(max_us, 4000.0);
  }

  sys.shutdown();
}
