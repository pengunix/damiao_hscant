#include "motor_control_system.hpp"

#include <rclcpp/rclcpp.hpp>
#include <sys/resource.h>
#include <atomic>
#include <csignal>
#include <memory>
#include <string>
#include <thread>

namespace {

std::atomic<bool> g_stop_requested{false};

extern "C" void sigint_handler(int /*signal*/) {
  // Async-signal-safe: only set an atomic flag.
  g_stop_requested.store(true, std::memory_order_release);
}

}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("motor_node");

  std::string config_file;
  for (int i = 1; i < argc; ++i) {
    if (std::string(argv[i]) == "--config" && i + 1 < argc) {
      config_file = argv[i + 1];
      break;
    }
  }
  RCLCPP_INFO(node->get_logger(), "Using config file: %s", config_file.c_str());

  const int ncpu = motor_rt::get_online_cpu_count();
  int rt_loop_cpu = -1;
  int can_rx_cpu = -1;
  int can_tx_cpu = -1;
  int ros_first_cpu = -1;
  int ros_last_cpu = -1;
  if (ncpu >= 8) {
    // big.LITTLE layout: Cortex-A72 (4..7) for RT control/buses, Cortex-A53 (0..3) for ROS/DDS.
    rt_loop_cpu = 4;
    can_rx_cpu = 5;
    can_tx_cpu = 6;
    ros_first_cpu = 0;
    ros_last_cpu = 3;
  } else if (ncpu >= 2) {
    rt_loop_cpu = ncpu - 1;
    can_rx_cpu = ncpu - 1;
    can_tx_cpu = ncpu - 1;
    ros_first_cpu = 0;
    ros_last_cpu = 0;
  }

  auto motor_system = std::make_unique<motor_app::MotorControlSystem>();

  if (!motor_system->loadConfiguration(config_file)) {
    RCLCPP_ERROR(node->get_logger(), "Failed to load motor configuration");
    rclcpp::shutdown();
    return 1;
  }

  if (!motor_system->initialize(75, can_tx_cpu, can_rx_cpu)) {
    RCLCPP_ERROR(node->get_logger(), "Failed to initialize motor control system");
    rclcpp::shutdown();
    return 1;
  }

  struct sigaction sa {};
  sa.sa_handler = sigint_handler;
  sigemptyset(&sa.sa_mask);
  sa.sa_flags = 0;
  if (sigaction(SIGINT, &sa, nullptr) != 0 || sigaction(SIGTERM, &sa, nullptr) != 0) {
    RCLCPP_ERROR(node->get_logger(), "Failed to register signal handlers");
    motor_system->shutdown();
    rclcpp::shutdown();
    return 1;
  }

  auto cmd_sub = node->create_subscription<motor_ros::msg::Command>(
      "/dm_cmd", 10,
      [&motor_system](const motor_ros::msg::Command::SharedPtr msg) -> void {
        motor_system->cmdCallback(msg);
      });

  auto state_pub = node->create_publisher<motor_ros::msg::State>("/dm_states", 10);

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  std::thread executor_thread([&executor, ros_first_cpu, ros_last_cpu]() {
    if (ros_first_cpu >= 0) {
      motor_rt::pin_thread_to_core_range(ros_first_cpu, ros_last_cpu);
    }
    executor.spin();
  });

  std::thread pub_thread([&motor_system, &state_pub, ros_first_cpu, ros_last_cpu]() {
    if (ros_first_cpu >= 0) {
      motor_rt::pin_thread_to_core_range(ros_first_cpu, ros_last_cpu);
    }
    while (!g_stop_requested.load(std::memory_order_acquire) && rclcpp::ok()) {
      motor_system->waitAndPublishState(state_pub, 20);
    }
  });

  struct rlimit rt_lim {};
  if (getrlimit(RLIMIT_RTPRIO, &rt_lim) == 0 && rt_lim.rlim_cur == 0 && geteuid() != 0) {
    RCLCPP_WARN(node->get_logger(),
                "RLIMIT_RTPRIO is 0 and not root; SCHED_FIFO/mlockall may fail with EPERM. "
                "Run with sudo, chrt, CAP_SYS_NICE/CAP_IPC_LOCK, or configure limits.conf.");
  }

  RCLCPP_INFO(node->get_logger(),
              "Motor node starting %.1fHz RT loop (period=%ld ns, SCHED_FIFO prio=80, rt_cpu=%d, rx_cpu=%d, tx_cpu=%d)",
              motor_system->controlRateHz(),
              static_cast<long>(motor_system->controlPeriodNs()),
              rt_loop_cpu, can_rx_cpu, can_tx_cpu);

  motor_app::RtLoopOptions rt_opts{};
  rt_opts.period_ns = motor_system->controlPeriodNs();
  rt_opts.rt_priority = 80;
  rt_opts.rt_cpu = rt_loop_cpu;
  rt_opts.lock_memory = true;
  rt_opts.max_iterations = 0;

  motor_rt::JitterRecorder<4096> jitter;
  const auto report = motor_system->runRtLoop(rt_opts, g_stop_requested, jitter);

  RCLCPP_INFO(node->get_logger(),
              "RT loop stopped: policy=%s(prio=%d, sched_err=%d), mlock=%s(err=%d), "
              "iters=%zu, overruns=%zu, jitter_us(min=%.2f, mean=%.2f, p99=%.2f, max=%.2f), exec_max_us=%.2f",
              report.rt_setup.active_policy == SCHED_FIFO ? "SCHED_FIFO" : "SCHED_OTHER",
              report.rt_setup.active_priority,
              report.rt_setup.sched_errno,
              report.mlock_ok ? "ok" : "failed",
              report.mlock_errno,
              jitter.count(),
              jitter.overrun_count(),
              static_cast<double>(jitter.min_abs_jitter_ns()) / 1000.0,
              jitter.mean_abs_jitter_ns() / 1000.0,
              static_cast<double>(jitter.percentile_abs_jitter_ns(99.0)) / 1000.0,
              static_cast<double>(jitter.max_abs_jitter_ns()) / 1000.0,
              static_cast<double>(jitter.max_exec_ns()) / 1000.0);

  motor_system->logDiagnostics();
  g_stop_requested.store(true, std::memory_order_release);
  motor_system->wakePublisher();
  motor_system->shutdown();

  executor.cancel();
  if (executor_thread.joinable()) {
    executor_thread.join();
  }
  if (pub_thread.joinable()) {
    pub_thread.join();
  }
  if (rclcpp::ok()) {
    rclcpp::shutdown();
  }
  return 0;
}
