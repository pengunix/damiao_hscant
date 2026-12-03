#include "motor_control_system.hpp"

#include <gtest/gtest.h>
#include <sys/resource.h>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <memory>
#include <string>
#include <thread>
#include <unistd.h>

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

class MockCanTransport final : public motor::ICanTransport {
 public:
  explicit MockCanTransport(std::string iface) : iface_(std::move(iface)) {}

  bool send_frame(const struct can_frame& frame) noexcept override {
    tx_count_.fetch_add(1, std::memory_order_relaxed);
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

 private:
  static void fill_feedback(struct can_frame& frame, uint32_t master_id) noexcept {
    frame.can_id = master_id;
    frame.can_dlc = 8;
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

// Zero-allocation mock RS485 serial transport synthesizing valid 26-byte CRC32 feedback packets.
class MockSerialTransport final : public motor::ISerialTransport {
 public:
  explicit MockSerialTransport(std::string port, int32_t pos_raw = 0)
      : port_(std::move(port)), pos_raw_(pos_raw) {}

  bool open(const char* /*port*/, int /*baudrate*/) noexcept override {
    open_ = true;
    return true;
  }
  void close() noexcept override { open_ = false; }
  bool is_open() const noexcept override { return open_; }

  bool write_all(const uint8_t* data, size_t len) noexcept override {
    if (!open_ || data == nullptr || len != motor::IM6014Protocol::kTxPacketSize) {
      return false;
    }
    if (data[0] != 0xFE || data[1] != 0xEE) {
      return false;
    }
    tx_count_.fetch_add(1, std::memory_order_relaxed);
    const uint8_t motor_id = data[2] & 0x0F;
    const uint8_t mode = (data[2] >> 4) & 0x07;
    if (mode == 1) {
      last_motor_id_.store(motor_id, std::memory_order_release);
      rx_pending_.store(true, std::memory_order_release);
    }
    return true;
  }

  int wait_and_read(uint8_t* buf, size_t max_len, int timeout_ms) noexcept override {
    if (rx_pending_.exchange(false, std::memory_order_acq_rel)) {
      return fill_feedback_packet(buf, max_len, last_motor_id_.load(std::memory_order_acquire), pos_raw_);
    }
    motor_rt::sleep_relative_ns(static_cast<int64_t>(timeout_ms) * 1000000LL);
    return 0;
  }

  int read_nonblocking(uint8_t* buf, size_t max_len) noexcept override {
    if (rx_pending_.exchange(false, std::memory_order_acq_rel)) {
      return fill_feedback_packet(buf, max_len, last_motor_id_.load(std::memory_order_acquire), pos_raw_);
    }
    return 0;
  }

  const char* port_name() const noexcept override { return port_.c_str(); }

  static int fill_feedback_packet(uint8_t* buf, size_t max_len,
                                  uint8_t motor_id, int32_t pos_raw) noexcept {
    if (max_len < motor::IM6014Protocol::kRxPacketSize) {
      return 0;
    }
    std::memset(buf, 0, motor::IM6014Protocol::kRxPacketSize);
    buf[0] = 0xFC;
    buf[1] = 0xEE;
    buf[2] = static_cast<uint8_t>((motor_id & 0x0F) | (1u << 4));
    buf[3] = 35;  // driver temp 35C
    buf[4] = 40;  // winding temp 40C
    buf[5] = 48;  // 24.0V
    std::memcpy(&buf[10], &pos_raw, sizeof(pos_raw));
    const uint32_t crc = motor::IM6014Protocol::calculate_crc32(&buf[2], 20);
    std::memcpy(&buf[22], &crc, sizeof(crc));
    return static_cast<int>(motor::IM6014Protocol::kRxPacketSize);
  }

 private:
  std::string port_;
  int32_t pos_raw_{0};
  bool open_{true};
  std::atomic<uint64_t> tx_count_{0};
  std::atomic<uint8_t> last_motor_id_{0};
  std::atomic<bool> rx_pending_{false};
};

std::string write_can_test_config_yaml() {
  const std::string path = "/tmp/motor_ros_rt_can_test.yaml";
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
  FL: { name: "Front Left", can_port: "can0", motors: [FL_M0, FL_M1, FL_M2, FL_M3], directions: [1, 1, 1, -1], zero_position_indices: 2, zero_position_offset: 1 }
  FR: { name: "Front Right", can_port: "can1", motors: [FR_M0, FR_M1, FR_M2, FR_M3], directions: [1, -1, 1, -1], zero_position_indices: 2, zero_position_offset: -1 }
  BL: { name: "Back Left", can_port: "can2", motors: [BL_M0, BL_M1, BL_M2, BL_M3], directions: [-1, 1, 1, -1], zero_position_indices: 2, zero_position_offset: 1 }
  BR: { name: "Back Right", can_port: "can3", motors: [BR_M0, BR_M1, BR_M2, BR_M3], directions: [-1, -1, 1, -1], zero_position_indices: 2, zero_position_offset: -1 }
)";
  return path;
}

std::string write_rs485_test_config_yaml() {
  const std::string path = "/tmp/motor_ros_rt_rs485_test.yaml";
  std::ofstream ofs(path);
  ofs << R"(global:
  zero_position: 0.0
  calf_gear_ratio: 1.0
  baudrate: 6000000
  tx_pacing_us: 200

motors:
  FL_M0: { motor_type: IM6014, slave_id: 0 }
  FL_M1: { motor_type: IM6014, slave_id: 1 }
  FL_M2: { motor_type: IM6014, slave_id: 2 }
  FL_M3: { motor_type: IM6014, slave_id: 3 }
  FR_M0: { motor_type: IM6014, slave_id: 0 }
  FR_M1: { motor_type: IM6014, slave_id: 1 }
  FR_M2: { motor_type: IM6014, slave_id: 2 }
  FR_M3: { motor_type: IM6014, slave_id: 3 }
  BL_M0: { motor_type: IM6014, slave_id: 0 }
  BL_M1: { motor_type: IM6014, slave_id: 1 }
  BL_M2: { motor_type: IM6014, slave_id: 2 }
  BL_M3: { motor_type: IM6014, slave_id: 3 }
  BR_M0: { motor_type: IM6014, slave_id: 0 }
  BR_M1: { motor_type: IM6014, slave_id: 1 }
  BR_M2: { motor_type: IM6014, slave_id: 2 }
  BR_M3: { motor_type: IM6014, slave_id: 3 }

legs:
  FL: { name: "Front Left", bus_type: "rs485", serial_port: "/dev/ttyUSB0", motors: [FL_M0, FL_M1, FL_M2, FL_M3], directions: [1, 1, 1, -1] }
  FR: { name: "Front Right", bus_type: "rs485", serial_port: "/dev/ttyUSB1", motors: [FR_M0, FR_M1, FR_M2, FR_M3], directions: [1, -1, 1, -1] }
  BL: { name: "Back Left", bus_type: "rs485", serial_port: "/dev/ttyUSB2", motors: [BL_M0, BL_M1, BL_M2, BL_M3], directions: [-1, 1, 1, -1] }
  BR: { name: "Back Right", bus_type: "rs485", serial_port: "/dev/ttyUSB3", motors: [BR_M0, BR_M1, BR_M2, BR_M3], directions: [-1, -1, 1, -1] }
)";
  return path;
}

void run_jitter_benchmark(motor_app::MotorControlSystem& sys, const char* label) {
  const int ncpu = motor_rt::get_online_cpu_count();
  const int rt_cpu = (ncpu >= 8) ? 4 : (ncpu >= 2 ? ncpu - 1 : -1);

  std::atomic<bool> stop_flag{false};
  motor_app::RtLoopOptions opts{};
  opts.period_ns = 5000000;  // 200 Hz (5,000 us)
  opts.rt_priority = 80;
  opts.rt_cpu = rt_cpu;
  opts.lock_memory = true;
  opts.max_iterations = 1000;  // 5 seconds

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
      "\n=== 200Hz Main Loop Jitter Report [%s] ===\n"
      "  Policy         : %s (prio=%d, sched_err=%d)\n"
      "  mlockall       : %s (err=%d)\n"
      "  RT CPU         : %d (online=%d)\n"
      "  Iterations     : %zu\n"
      "  Overruns (>5ms): %zu\n"
      "  Wakeup Jitter  : min=%.2f us, mean=%.2f us, p95=%.2f us, p99=%.2f us, max=%.2f us\n"
      "  Exec Time      : mean=%.2f us, max=%.2f us\n"
      "==========================================\n",
      label,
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
    EXPECT_LT(p99_us, 2000.0);
    EXPECT_LT(max_us, 4000.0);
  }
}

}  // namespace

TEST(RealtimeMotorTest, IM6014ProtocolCodecAndCrc) {
  std::array<uint8_t, motor::IM6014Protocol::kTxPacketSize> tx{};
  motor::IM6014Protocol::build_control_packet(
      3, 1, true, 1.5f, -2.0f, 3.1415926f, 20.0f, 1.5f, tx);
  EXPECT_EQ(tx[0], 0xFE);
  EXPECT_EQ(tx[1], 0xEE);
  EXPECT_EQ(tx[2], static_cast<uint8_t>(3u | (1u << 4) | (1u << 7)));
  uint32_t tx_crc = 0;
  std::memcpy(&tx_crc, &tx[16], 4);
  EXPECT_EQ(tx_crc, motor::IM6014Protocol::calculate_crc32(tx.data(), 16));

  uint8_t rx[motor::IM6014Protocol::kRxPacketSize]{};
  // pos_raw = round(1.0 * RATIO * 32768 / (2*pi)) -> ~1.0 rad
  const int32_t expected_pos_raw = static_cast<int32_t>(
      std::round(1.0 * motor::IM6014Protocol::kRatio * 32768.0 / (2.0 * motor::IM6014Protocol::kPi)));
  MockSerialTransport::fill_feedback_packet(rx, sizeof(rx), 2, expected_pos_raw);

  motor::IM6014Feedback fb{};
  ASSERT_TRUE(motor::IM6014Protocol::parse_feedback_packet(rx, sizeof(rx), fb));
  EXPECT_EQ(fb.motor_id, 2);
  EXPECT_EQ(fb.mode, 1);
  EXPECT_NEAR(fb.position, 1.0f, 1e-3f);
  EXPECT_FLOAT_EQ(fb.voltage, 24.0f);

  rx[10] ^= 0xFF;  // corrupt payload -> CRC must reject
  EXPECT_FALSE(motor::IM6014Protocol::parse_feedback_packet(rx, sizeof(rx), fb));
}

TEST(RealtimeMotorTest, ZeroDynamicAllocationInCanControlLoop) {
  const std::string cfg_path = write_can_test_config_yaml();
  motor_app::MotorControlSystem sys;
  ASSERT_TRUE(sys.loadConfiguration(cfg_path));
  ASSERT_TRUE(sys.initialize(
      75, -1, -1,
      [](const std::string& port) { return std::make_unique<MockCanTransport>(port); }));
  ASSERT_EQ(sys.totalMotors(), 16u);

  sys.controlStep();
  sys.updateState(true);

  {
    AllocCounterGuard guard;
    for (int i = 0; i < 500; ++i) {
      sys.controlStep();
      sys.updateState(true);
    }
    EXPECT_EQ(guard.total_allocs(), 0u);
    EXPECT_EQ(guard.total_frees(), 0u);
  }

  sys.shutdown();
}

TEST(RealtimeMotorTest, ZeroDynamicAllocationInRs485ControlLoop) {
  const std::string cfg_path = write_rs485_test_config_yaml();
  motor_app::MotorControlSystem sys;
  ASSERT_TRUE(sys.loadConfiguration(cfg_path));
  ASSERT_TRUE(sys.initialize(
      75, -1, -1, nullptr,
      [](const std::string& port, int /*baudrate*/) {
        return std::make_unique<MockSerialTransport>(port, 66100);
      }));
  ASSERT_EQ(sys.totalMotors(), 16u);

  sys.controlStep();
  sys.updateState(true);

  {
    AllocCounterGuard guard;
    for (int i = 0; i < 500; ++i) {
      sys.controlStep();
      sys.updateState(true);
    }
    EXPECT_EQ(guard.total_allocs(), 0u);
    EXPECT_EQ(guard.total_frees(), 0u);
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

TEST(RealtimeMotorTest, MainLoopJitter200HzCAN) {
  const std::string cfg_path = write_can_test_config_yaml();
  motor_app::MotorControlSystem sys;
  const int ncpu = motor_rt::get_online_cpu_count();
  const int can_rx_cpu = (ncpu >= 8) ? 5 : -1;
  const int can_tx_cpu = (ncpu >= 8) ? 6 : -1;

  ASSERT_TRUE(sys.loadConfiguration(cfg_path));
  ASSERT_TRUE(sys.initialize(
      75, can_tx_cpu, can_rx_cpu,
      [](const std::string& port) { return std::make_unique<MockCanTransport>(port); }));

  run_jitter_benchmark(sys, "CAN");
  sys.shutdown();
}

TEST(RealtimeMotorTest, MainLoopJitter200HzRS485) {
  const std::string cfg_path = write_rs485_test_config_yaml();
  motor_app::MotorControlSystem sys;
  const int ncpu = motor_rt::get_online_cpu_count();
  const int rx_cpu = (ncpu >= 8) ? 5 : -1;
  const int tx_cpu = (ncpu >= 8) ? 6 : -1;

  ASSERT_TRUE(sys.loadConfiguration(cfg_path));
  ASSERT_TRUE(sys.initialize(
      75, tx_cpu, rx_cpu, nullptr,
      [](const std::string& port, int /*baudrate*/) {
        return std::make_unique<MockSerialTransport>(port, 0);
      }));

  run_jitter_benchmark(sys, "RS485_IM6014");
  sys.shutdown();
}

TEST(RealtimeMotorTest, LoadAllExampleConfFilesAndControlRate) {
  const std::string conf_dir = SOURCE_CONF_DIR;
  struct Case {
    const char* file;
    size_t expected_legs;
    size_t expected_motors;
    double expected_rate_hz;
    int64_t expected_period_ns;
  };
  const Case cases[] = {
      {"motors.yaml", 4, 16, 200.0, 5000000},
      {"damiao_foot.yaml", 4, 12, 200.0, 5000000},
      {"damiao_wheel.yaml", 4, 12, 200.0, 5000000},
      {"rs_wheel.yaml", 4, 16, 200.0, 5000000},
      {"im6014.yaml", 4, 16, 200.0, 5000000},
      {"mixed_can_rs485.yaml", 4, 16, 500.0, 2000000},
  };

  for (const auto& c : cases) {
    motor_app::MotorControlSystem sys;
    const std::string path = conf_dir + "/" + c.file;
    ASSERT_TRUE(sys.loadConfiguration(path)) << "Failed loading " << path;
    EXPECT_DOUBLE_EQ(sys.controlRateHz(), c.expected_rate_hz) << c.file;
    EXPECT_EQ(sys.controlPeriodNs(), c.expected_period_ns) << c.file;
  }
}

TEST(RealtimeMotorTest, MixedCanAndRs485ZeroAllocAnd500HzJitter) {
  const std::string cfg_path = std::string(SOURCE_CONF_DIR) + "/mixed_can_rs485.yaml";
  motor_app::MotorControlSystem sys;
  ASSERT_TRUE(sys.loadConfiguration(cfg_path));
  ASSERT_DOUBLE_EQ(sys.controlRateHz(), 500.0);
  ASSERT_EQ(sys.controlPeriodNs(), 2000000);

  const int ncpu = motor_rt::get_online_cpu_count();
  const int rt_cpu = (ncpu >= 8) ? 4 : (ncpu >= 2 ? ncpu - 1 : -1);
  const int rx_cpu = (ncpu >= 8) ? 5 : rt_cpu;
  const int tx_cpu = (ncpu >= 8) ? 6 : rt_cpu;

  ASSERT_TRUE(sys.initialize(
      75, tx_cpu, rx_cpu,
      [](const std::string& port) { return std::make_unique<MockCanTransport>(port); },
      [](const std::string& port, int /*baudrate*/) {
        return std::make_unique<MockSerialTransport>(port, 0);
      }));
  ASSERT_EQ(sys.numLegs(), 4u);
  ASSERT_EQ(sys.totalMotors(), 16u);

  {
    AllocCounterGuard guard;
    for (int i = 0; i < 20; ++i) {
      sys.controlStep();
      sys.updateState(true);
    }
    EXPECT_EQ(guard.total_allocs(), 0u);
    EXPECT_EQ(guard.total_frees(), 0u);
  }
  motor_rt::sleep_relative_ns(50000000);  // Let TX threads drain before 500Hz jitter run

  std::atomic<bool> stop_flag{false};
  motor_app::RtLoopOptions opts{};
  opts.period_ns = sys.controlPeriodNs();  // 2,000,000 ns (500 Hz from YAML)
  opts.rt_priority = 80;
  opts.rt_cpu = rt_cpu;
  opts.lock_memory = true;
  opts.max_iterations = 1000;  // 2 seconds @ 500 Hz

  motor_rt::JitterRecorder<4096> jitter;
  const auto report = sys.runRtLoop(opts, stop_flag, jitter);

  const double p99_us = static_cast<double>(jitter.percentile_abs_jitter_ns(99.0)) / 1000.0;
  const double max_us = static_cast<double>(jitter.max_abs_jitter_ns()) / 1000.0;
  const double max_exec_us = static_cast<double>(jitter.max_exec_ns()) / 1000.0;

  std::printf(
      "\n=== %.0fHz Mixed CAN+RS485 Loop Jitter Report ===\n"
      "  Policy         : %s (prio=%d)\n"
      "  mlockall       : %s\n"
      "  Iterations     : %zu | Overruns (>2ms): %zu\n"
      "  Wakeup Jitter  : min=%.2f us, mean=%.2f us, p95=%.2f us, p99=%.2f us, max=%.2f us\n"
      "  Exec Time      : mean=%.2f us, max=%.2f us\n"
      "==================================================\n",
      sys.controlRateHz(),
      report.rt_setup.active_policy == SCHED_FIFO ? "SCHED_FIFO" : "SCHED_OTHER",
      report.rt_setup.active_priority,
      report.mlock_ok ? "OK" : "FAILED",
      jitter.count(),
      jitter.overrun_count(),
      static_cast<double>(jitter.min_abs_jitter_ns()) / 1000.0,
      jitter.mean_abs_jitter_ns() / 1000.0,
      static_cast<double>(jitter.percentile_abs_jitter_ns(95.0)) / 1000.0,
      p99_us,
      max_us,
      jitter.mean_exec_ns() / 1000.0,
      max_exec_us);

  EXPECT_EQ(jitter.count(), 1000u);
  EXPECT_EQ(jitter.overrun_count(), 0u);
  EXPECT_LT(max_exec_us, 500.0);
  if (report.rt_setup.active_policy == SCHED_FIFO) {
    EXPECT_LT(p99_us, 500.0);
    EXPECT_LT(max_us, 1000.0);
  } else {
    EXPECT_LT(max_us, 1800.0);
  }

  sys.shutdown();
}

#include <fcntl.h>
#include <poll.h>

TEST(RealtimeMotorTest, LinuxSerialTransportPtyRoundTripLatency) {
  int master_fd = ::posix_openpt(O_RDWR | O_NOCTTY | O_NONBLOCK);
  ASSERT_GE(master_fd, 0);
  ASSERT_EQ(::grantpt(master_fd), 0);
  ASSERT_EQ(::unlockpt(master_fd), 0);
  char slave_name[128]{};
  ASSERT_EQ(::ptsname_r(master_fd, slave_name, sizeof(slave_name)), 0);

  motor::LinuxSerialTransport serial;
  ASSERT_TRUE(serial.open(slave_name, 115200));

  // Echo responder thread on PTY master simulating IM6014 feedback turnaround.
  std::atomic<bool> done{false};
  std::thread responder([&]() {
    uint8_t req[64]{};
    uint8_t rsp[motor::IM6014Protocol::kRxPacketSize]{};
    MockSerialTransport::fill_feedback_packet(rsp, sizeof(rsp), 1, 0);
    while (!done.load(std::memory_order_acquire)) {
      struct pollfd pfd {master_fd, POLLIN, 0};
      if (::poll(&pfd, 1, 5) > 0 && (pfd.revents & POLLIN) != 0) {
        const ssize_t n = ::read(master_fd, req, sizeof(req));
        if (n == static_cast<ssize_t>(motor::IM6014Protocol::kTxPacketSize)) {
          const ssize_t wn = ::write(master_fd, rsp, sizeof(rsp)); (void)wn;
        }
      }
    }
  });

  std::array<uint8_t, motor::IM6014Protocol::kTxPacketSize> tx{};
  motor::IM6014Protocol::build_control_packet(1, 1, true, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, tx);
  uint8_t rx[64]{};

  double max_rtt_us = 0.0;
  double sum_rtt_us = 0.0;
  constexpr int kIters = 100;
  for (int i = 0; i < kIters; ++i) {
    struct timespec t0 {};
    clock_gettime(CLOCK_MONOTONIC, &t0);
    ASSERT_TRUE(serial.write_all(tx.data(), tx.size()));

    size_t got = 0;
    while (got < motor::IM6014Protocol::kRxPacketSize) {
      const int n = serial.wait_and_read(rx + got, sizeof(rx) - got, 50);
      ASSERT_GT(n, 0);
      got += static_cast<size_t>(n);
    }
    motor::IM6014Feedback fb{};
    ASSERT_TRUE(motor::IM6014Protocol::parse_feedback_packet(
        rx, motor::IM6014Protocol::kRxPacketSize, fb));

    struct timespec t1 {};
    clock_gettime(CLOCK_MONOTONIC, &t1);
    const double rtt = static_cast<double>(motor_rt::timespec_diff_ns(t1, t0)) / 1000.0;
    sum_rtt_us += rtt;
    if (rtt > max_rtt_us) max_rtt_us = rtt;
  }

  done.store(true, std::memory_order_release);
  responder.join();
  serial.close();
  ::close(master_fd);

  std::printf("[INFO] PTY Serial TX->RX RTT (%d iters): mean=%.2f us, max=%.2f us (ASYNC_LOW_LATENCY=%s)\n",
              kIters, sum_rtt_us / kIters, max_rtt_us,
              serial.low_latency_enabled() ? "ON" : "unsupported-on-pty");
  EXPECT_LT(sum_rtt_us / kIters, 1000.0);
}

#include "rs485_loopback.hpp"
#include <sys/socket.h>

namespace {

class SocketPairSerialTransport final : public motor::ISerialTransport {
 public:
  explicit SocketPairSerialTransport(int fd, std::string name)
      : fd_(fd), name_(std::move(name)) {}
  ~SocketPairSerialTransport() override { close(); }

  bool open(const char* /*port*/, int /*baudrate*/) noexcept override { return fd_ >= 0; }
  void close() noexcept override {
    if (fd_ >= 0) {
      ::close(fd_);
      fd_ = -1;
    }
  }
  bool is_open() const noexcept override { return fd_ >= 0; }

  bool write_all(const uint8_t* data, size_t len) noexcept override {
    if (fd_ < 0 || data == nullptr) return false;
    size_t sent = 0;
    while (sent < len) {
      const ssize_t n = ::write(fd_, data + sent, len - sent);
      if (n > 0) {
        sent += static_cast<size_t>(n);
      } else if (n < 0 && errno == EINTR) {
        continue;
      } else if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
        struct pollfd pfd {fd_, POLLOUT, 0};
        if (::poll(&pfd, 1, 5) <= 0) return false;
      } else {
        return false;
      }
    }
    return true;
  }

  int wait_and_read(uint8_t* buf, size_t max_len, int timeout_ms) noexcept override {
    if (fd_ < 0) return -1;
    struct pollfd pfd {fd_, POLLIN, 0};
    int rc = 0;
    do {
      rc = ::poll(&pfd, 1, timeout_ms);
    } while (rc == -1 && errno == EINTR);
    if (rc <= 0 || (pfd.revents & POLLIN) == 0) return rc;
    return read_nonblocking(buf, max_len);
  }

  int read_nonblocking(uint8_t* buf, size_t max_len) noexcept override {
    if (fd_ < 0) return -1;
    for (;;) {
      const ssize_t n = ::read(fd_, buf, max_len);
      if (n > 0) return static_cast<int>(n);
      if (n == 0) return 0;
      if (errno == EINTR) continue;
      if (errno == EAGAIN || errno == EWOULDBLOCK) return 0;
      return -1;
    }
  }

  const char* port_name() const noexcept override { return name_.c_str(); }

 private:
  int fd_{-1};
  std::string name_;
};

}  // namespace

TEST(RealtimeMotorTest, DualPortRs485LoopbackLatency) {
  int fds[2]{-1, -1};
  ASSERT_EQ(::socketpair(AF_UNIX, SOCK_STREAM | SOCK_NONBLOCK, 0, fds), 0);

  SocketPairSerialTransport port_a(fds[0], "mock_ttyUSB0");
  SocketPairSerialTransport port_b(fds[1], "mock_ttyUSB1");

  const auto res = rs485_test::run_dual_port_loopback(
      port_a, port_b, 100, true, 0, 20, 200000, 80, -1, -1);

  std::printf(
      "[INFO] Dual-Port Loopback (100 iters): valid=%zu/%d, timeouts=%d, crc_err=%d, "
      "oneway_mean=%.2f us, rtt_mean=%.2f us (max=%.2f us)\n",
      res.one_way.valid_count, res.iterations, res.timeouts, res.crc_errors,
      res.one_way.mean_us, res.round_trip.mean_us, res.round_trip.max_us);

  EXPECT_EQ(res.one_way.valid_count, 100u);
  EXPECT_EQ(res.round_trip.valid_count, 100u);
  EXPECT_EQ(res.timeouts, 0);
  EXPECT_EQ(res.crc_errors, 0);
  EXPECT_EQ(res.seq_mismatches, 0);
  EXPECT_LT(res.round_trip.mean_us, 1000.0);
}

TEST(RealtimeMotorTest, RejectUnimplementedRsNativeProtocol) {
  const std::string path = "/tmp/motor_ros_rs_native_test.yaml";
  {
    std::ofstream ofs(path);
    ofs << R"(global:
  control_rate: 200
motors:
  M0: { motor_type: RS06, protocol: rs_native, slave_id: 1, master_id: 11 }
legs:
  FL: { name: "Front Left", can_port: "can0", motors: [M0], directions: [1] }
)";
  }
  motor_app::MotorControlSystem sys;
  ASSERT_TRUE(sys.loadConfiguration(path));
  EXPECT_FALSE(sys.initialize(
      75, -1, -1,
      [](const std::string& port) { return std::make_unique<MockCanTransport>(port); }));
}
