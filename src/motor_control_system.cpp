#include "motor_control_system.hpp"

#include <yaml-cpp/yaml.h>
#include <cerrno>
#include <cmath>
#include <cstring>

namespace motor_app {

MotorControlSystem::MotorControlSystem() {
  if (sem_init(&state_sem_, 0, 0) == 0) {
    sem_initialized_ = true;
  }
}

MotorControlSystem::~MotorControlSystem() {
  shutdown();
  if (sem_initialized_) {
    sem_destroy(&state_sem_);
    sem_initialized_ = false;
  }
}

motor::MotorType MotorControlSystem::stringToMotorType(const std::string& type_str) {
  static const std::map<std::string, motor::MotorType> type_map = {
      {"DM4310", motor::DM4310},
      {"DM4310_48V", motor::DM4310_48V},
      {"DM4340", motor::DM4340},
      {"DM4340_48V", motor::DM4340_48V},
      {"DM6006", motor::DM6006},
      {"DM8006", motor::DM8006},
      {"DM8009", motor::DM8009},
      {"DM10010L", motor::DM10010L},
      {"DM10010", motor::DM10010},
      {"DMH3510", motor::DMH3510},
      {"DMH6215", motor::DMH6215},
      {"DMG6220", motor::DMG6220},
      {"RS00", motor::RS00},
      {"RS01", motor::RS01},
      {"RS02", motor::RS02},
      {"RS03", motor::RS03},
      {"RS04", motor::RS04},
      {"RS05", motor::RS05},
      {"RS06", motor::RS06},
      {"IM6014", motor::IM6014},
      {"UNITREE", motor::IM6014},
      {"GO_M8010", motor::IM6014},
  };

  auto it = type_map.find(type_str);
  if (it != type_map.end()) {
    return it->second;
  }
  LOGE("Unknown motor type: %s, defaulting to RS06", type_str.c_str());
  return motor::RS06;
}

bool MotorControlSystem::isRs485Motor(motor::MotorType type) noexcept {
  return type == motor::IM6014;
}

bool MotorControlSystem::loadConfiguration(const std::string& config_file) {
  try {
    YAML::Node config = YAML::LoadFile(config_file);

    if (!config["global"]) {
      LOGE("Missing 'global' section in config file");
      return false;
    }
    const auto global = config["global"];
    if (global["zero_position"]) {
      zero_position_ = global["zero_position"].as<float>();
    }
    if (global["calf_gear_ratio"]) {
      calf_gear_ratio_ = global["calf_gear_ratio"].as<float>();
    }
    if (global["baudrate"]) {
      default_baudrate_ = global["baudrate"].as<int>();
    }
    if (global["tx_pacing_us"]) {
      default_tx_pacing_ns_ =
          static_cast<int64_t>(global["tx_pacing_us"].as<int>()) * 1000LL;
    }
    if (global["can_tx_pacing_us"]) {
      default_can_tx_pacing_ns_ =
          static_cast<int64_t>(global["can_tx_pacing_us"].as<int>()) * 1000LL;
    }

    double parsed_rate_hz = 200.0;
    if (global["control_rate"]) {
      parsed_rate_hz = global["control_rate"].as<double>();
    } else if (global["control_frequency"]) {
      parsed_rate_hz = global["control_frequency"].as<double>();
    } else if (global["frequency"]) {
      parsed_rate_hz = global["frequency"].as<double>();
    } else if (global["loop_rate"]) {
      parsed_rate_hz = global["loop_rate"].as<double>();
    }
    if (!std::isfinite(parsed_rate_hz) || parsed_rate_hz <= 0.0 || parsed_rate_hz > 5000.0) {
      LOGE("Invalid control_rate: %.2f Hz (must be in (0, 5000])", parsed_rate_hz);
      return false;
    }
    control_rate_hz_ = parsed_rate_hz;
    control_period_ns_ = static_cast<int64_t>(std::llround(1000000000.0 / control_rate_hz_));

    if (!config["motors"]) {
      LOGE("Missing 'motors' section in config file");
      return false;
    }

    motor_configs_.clear();
    for (const auto& motor_node : config["motors"]) {
      std::string motor_name = motor_node.first.as<std::string>();
      YAML::Node motor_data = motor_node.second;

      MotorConfig cfg;
      cfg.name = motor_name;
      cfg.motor_type = stringToMotorType(motor_data["motor_type"].as<std::string>());
      if (motor_data["protocol"]) {
        cfg.protocol = motor_data["protocol"].as<std::string>();
      }
      if (motor_data["slave_id"]) {
        cfg.slave_id = static_cast<uint8_t>(motor_data["slave_id"].as<int>());
      } else if (motor_data["id"]) {
        cfg.slave_id = static_cast<uint8_t>(motor_data["id"].as<int>());
      } else {
        LOGE("Motor %s missing 'slave_id' or 'id'", motor_name.c_str());
        return false;
      }
      if (motor_data["master_id"]) {
        cfg.master_id = static_cast<uint8_t>(motor_data["master_id"].as<int>());
      } else {
        cfg.master_id = cfg.slave_id;
      }

      motor_configs_[motor_name] = cfg;
    }

    if (!config["legs"]) {
      LOGE("Missing 'legs' section in config file");
      return false;
    }

    leg_configs_.clear();
    leg_names_.clear();
    for (const auto& leg_node : config["legs"]) {
      std::string leg_name = leg_node.first.as<std::string>();
      YAML::Node leg_data = leg_node.second;

      LegConfig cfg;
      cfg.name = leg_data["name"].as<std::string>();
      if (leg_data["can_port"]) {
        cfg.can_port = leg_data["can_port"].as<std::string>();
      }
      if (leg_data["serial_port"]) {
        cfg.serial_port = leg_data["serial_port"].as<std::string>();
      }
      if (leg_data["port"]) {
        const std::string p = leg_data["port"].as<std::string>();
        if (p.rfind("/dev/", 0) == 0 && cfg.serial_port.empty()) {
          cfg.serial_port = p;
        } else if (cfg.can_port.empty()) {
          cfg.can_port = p;
        }
      }
      if (cfg.can_port.empty() && cfg.serial_port.empty()) {
        LOGE("Leg %s missing 'can_port', 'serial_port', or 'port'", leg_name.c_str());
        return false;
      }

      if (leg_data["bus_type"]) {
        cfg.bus_type = leg_data["bus_type"].as<std::string>();
      }
      if (leg_data["protocol"]) {
        cfg.protocol = leg_data["protocol"].as<std::string>();
      }
      cfg.baudrate = leg_data["baudrate"] ? leg_data["baudrate"].as<int>() : default_baudrate_;
      cfg.tx_pacing_ns = leg_data["tx_pacing_us"]
                             ? static_cast<int64_t>(leg_data["tx_pacing_us"].as<int>()) * 1000LL
                             : default_tx_pacing_ns_;
      cfg.can_tx_pacing_ns = leg_data["can_tx_pacing_us"]
                                 ? static_cast<int64_t>(leg_data["can_tx_pacing_us"].as<int>()) * 1000LL
                                 : default_can_tx_pacing_ns_;

      cfg.num_motors = 0;
      cfg.zero_position_indices = leg_data["zero_position_indices"]
                                      ? leg_data["zero_position_indices"].as<int>()
                                      : -1;
      cfg.zero_position_offset = leg_data["zero_position_offset"]
                                     ? leg_data["zero_position_offset"].as<int>()
                                     : 0;

      for (const auto& motor_ref : leg_data["motors"]) {
        cfg.motor_names.push_back(motor_ref.as<std::string>());
        cfg.num_motors++;
      }

      for (const auto& dir : leg_data["directions"]) {
        cfg.directions.push_back(dir.as<int>());
      }

      if (cfg.directions.size() != static_cast<size_t>(cfg.num_motors)) {
        LOGE("Leg %s directions count (%zu) != motors count (%d)",
             leg_name.c_str(), cfg.directions.size(), cfg.num_motors);
        return false;
      }

      leg_configs_[leg_name] = cfg;
      leg_names_.push_back(leg_name);
    }

    if (leg_names_.size() > kMaxLegs) {
      LOGE("Too many legs (%zu > max %zu)", leg_names_.size(), kMaxLegs);
      return false;
    }

    LOGI("Configuration loaded successfully (control_rate=%.1f Hz, period=%ld ns)",
         control_rate_hz_, static_cast<long>(control_period_ns_));
    return true;
  } catch (const YAML::Exception& e) {
    LOGE("Failed to load configuration: %s", e.what());
    return false;
  }
}

bool MotorControlSystem::initialize(int can_rt_priority, int tx_cpu, int rx_cpu,
                                    TransportFactory transport_factory,
                                    SerialTransportFactory serial_factory) {
  num_runtime_legs_ = 0;
  total_motors_ = 0;

#ifdef USE_ROS
  motor_state_msg_.joint_names.clear();
  motor_state_msg_.pos.clear();
  motor_state_msg_.vel.clear();
  motor_state_msg_.tau.clear();
#endif

  std::map<std::string, motor::IMotorBus*> can_bus_by_port;
  std::map<std::string, motor::IMotorBus*> rs485_bus_by_port;

  auto get_or_create_can_bus = [&](const std::string& port,
                                   int64_t can_pacing_ns) -> motor::IMotorBus* {
    auto existing = can_bus_by_port.find(port);
    if (existing != can_bus_by_port.end()) {
      return existing->second;
    }
    std::unique_ptr<motor::IMotorBus> ctrl;
    if (transport_factory) {
      auto transport = transport_factory(port);
      if (!transport) {
        LOGE("CAN transport factory returned null for %s", port.c_str());
        return nullptr;
      }
      ctrl = std::make_unique<motor::DmMotorControl>(
          transport.get(), can_rt_priority, tx_cpu, rx_cpu, can_pacing_ns);
      owned_transports_.push_back(std::move(transport));
    } else {
      auto driver = std::make_unique<sockcanpp::CanDriver>(port, CAN_RAW);
      driver->setErrorFilter();
      ctrl = std::make_unique<motor::DmMotorControl>(
          driver.get(), can_rt_priority, tx_cpu, rx_cpu, can_pacing_ns);
      owned_drivers_.push_back(std::move(driver));
    }
    motor::IMotorBus* raw = ctrl.get();
    can_bus_by_port[port] = raw;
    owned_controllers_.push_back(std::move(ctrl));
    return raw;
  };

  auto get_or_create_rs485_bus = [&](const std::string& port, int baudrate,
                                     int64_t tx_pacing_ns) -> motor::IMotorBus* {
    auto existing = rs485_bus_by_port.find(port);
    if (existing != rs485_bus_by_port.end()) {
      return existing->second;
    }
    std::unique_ptr<motor::IMotorBus> ctrl;
    if (serial_factory) {
      auto st = serial_factory(port, baudrate);
      if (!st) {
        LOGE("Serial transport factory returned null for %s", port.c_str());
        return nullptr;
      }
      ctrl = std::make_unique<motor::UnitreeMotorControl>(
          st.get(), can_rt_priority, tx_cpu, rx_cpu, tx_pacing_ns);
      owned_serial_transports_.push_back(std::move(st));
    } else {
      auto rs_ctrl = std::make_unique<motor::UnitreeMotorControl>(
          port, baudrate, can_rt_priority, tx_cpu, rx_cpu, tx_pacing_ns);
      if (!rs_ctrl->is_connected()) {
        LOGE("Failed to open RS485 serial port %s", port.c_str());
        return nullptr;
      }
      ctrl = std::move(rs_ctrl);
    }
    motor::IMotorBus* raw = ctrl.get();
    rs485_bus_by_port[port] = raw;
    owned_controllers_.push_back(std::move(ctrl));
    return raw;
  };

  for (const auto& leg_name : leg_names_) {
    const auto& leg_config = leg_configs_[leg_name];
    if (num_runtime_legs_ >= kMaxLegs) {
      LOGE("Exceeded max legs (%zu)", kMaxLegs);
      return false;
    }
    if (static_cast<size_t>(leg_config.num_motors) > kMaxMotorsPerLeg) {
      LOGE("Leg %s exceeds max motors per leg (%zu)", leg_name.c_str(), kMaxMotorsPerLeg);
      return false;
    }

    RuntimeLeg& rt_leg = runtime_legs_[num_runtime_legs_];
    rt_leg.num_motors = 0;

    std::vector<std::shared_ptr<motor::Motor>> leg_can_motors;
    std::vector<std::shared_ptr<motor::Motor>> leg_rs485_motors;
    motor::IMotorBus* leg_can_bus = nullptr;
    motor::IMotorBus* leg_rs485_bus = nullptr;

    for (size_t i = 0; i < static_cast<size_t>(leg_config.num_motors); ++i) {
      const std::string& motor_name = leg_config.motor_names[i];
      auto m_it = motor_configs_.find(motor_name);
      if (m_it == motor_configs_.end()) {
        LOGE("Motor %s not found in motor configurations", motor_name.c_str());
        return false;
      }
      if (total_motors_ >= kMaxTotalMotors) {
        LOGE("Total motors exceeds max (%zu)", kMaxTotalMotors);
        return false;
      }

      const MotorConfig& mcfg = m_it->second;
      const std::string proto = !mcfg.protocol.empty() ? mcfg.protocol : leg_config.protocol;
      if (proto == "rs_native") {
        LOGE("Motor %s requests 'rs_native' protocol (rs_motor.cpp), which is not implemented yet.",
             motor_name.c_str());
        return false;
      }

      bool use_rs485 = isRs485Motor(mcfg.motor_type) || (proto == "unitree") || (proto == "rs485");
      if (leg_config.bus_type == "rs485" || leg_config.bus_type == "serial") {
        use_rs485 = true;
      } else if (leg_config.bus_type == "can") {
        use_rs485 = false;
      } else if (!use_rs485 && leg_config.can_port.empty() && !leg_config.serial_port.empty()) {
        use_rs485 = true;
      }

      motor::IMotorBus* bus = nullptr;
      if (use_rs485) {
        const std::string& port =
            !leg_config.serial_port.empty() ? leg_config.serial_port : leg_config.can_port;
        if (port.empty()) {
          LOGE("Leg %s motor %s requires RS485 serial_port", leg_name.c_str(), motor_name.c_str());
          return false;
        }
        if (leg_rs485_bus == nullptr) {
          LOGI("Initializing leg %s RS485 port %s (baudrate=%d)",
               leg_config.name.c_str(), port.c_str(), leg_config.baudrate);
          leg_rs485_bus = get_or_create_rs485_bus(port, leg_config.baudrate, leg_config.tx_pacing_ns);
          if (leg_rs485_bus == nullptr) {
            return false;
          }
        }
        bus = leg_rs485_bus;
      } else {
        const std::string& port = leg_config.can_port;
        if (port.empty()) {
          LOGE("Leg %s motor %s requires CAN can_port", leg_name.c_str(), motor_name.c_str());
          return false;
        }
        if (leg_can_bus == nullptr) {
          LOGI("Initializing leg %s CAN port %s", leg_config.name.c_str(), port.c_str());
          leg_can_bus = get_or_create_can_bus(port, leg_config.can_tx_pacing_ns);
          if (leg_can_bus == nullptr) {
            return false;
          }
        }
        bus = leg_can_bus;
      }

      auto motor_ptr = std::make_shared<motor::Motor>(
          mcfg.motor_type, mcfg.slave_id, mcfg.master_id);

      RuntimeMotorSlot& slot = rt_leg.motors[rt_leg.num_motors];
      slot.controller = bus;
      slot.motor_ptr = motor_ptr.get();
      slot.direction = leg_config.directions[i];
      if (leg_config.zero_position_indices == static_cast<int>(i)) {
        slot.cmd_zero_offset =
            zero_position_ * static_cast<float>(leg_config.zero_position_offset);
        slot.state_zero_offset = zero_position_;
        slot.gear_ratio = calf_gear_ratio_;
        slot.inv_gear_ratio = 1.0f / calf_gear_ratio_;
      } else {
        slot.cmd_zero_offset = 0.0f;
        slot.state_zero_offset = 0.0f;
        slot.gear_ratio = 1.0f;
        slot.inv_gear_ratio = 1.0f;
      }
      slot.flat_index = total_motors_;

      ++rt_leg.num_motors;
      ++total_motors_;

      if (use_rs485) {
        leg_rs485_motors.push_back(motor_ptr);
      } else {
        leg_can_motors.push_back(motor_ptr);
      }
      owned_motors_.push_back(motor_ptr);

#ifdef USE_ROS
      motor_state_msg_.joint_names.push_back(motor_name);
#endif
    }

    if (leg_can_bus != nullptr && !leg_can_motors.empty()) {
      leg_can_bus->addMotor(leg_can_motors);
    }
    if (leg_rs485_bus != nullptr && !leg_rs485_motors.empty()) {
      leg_rs485_bus->addMotor(leg_rs485_motors);
    }

    ++num_runtime_legs_;
  }

  active_cmds_.count = total_motors_;
  latest_state_frame_.count = total_motors_;
  pub_state_frame_.count = total_motors_;

#ifdef USE_ROS
  motor_state_msg_.pos.resize(total_motors_, 0.0);
  motor_state_msg_.vel.resize(total_motors_, 0.0);
  motor_state_msg_.tau.resize(total_motors_, 0.0);
#endif

  for (size_t i = 0; i < owned_controllers_.size(); ++i) {
    owned_controllers_[i]->enable();
    LOGI("Enabled motor bus controller[%zu]", i);
  }

  LOGI("=================================================");
  LOGI("Motor Initial Positions:");
  for (size_t l = 0; l < num_runtime_legs_; ++l) {
    const RuntimeLeg& leg = runtime_legs_[l];
    for (size_t i = 0; i < leg.num_motors; ++i) {
      const motor::Motor* m = leg.motors[i].motor_ptr;
      LOGI("  leg[%zu][%zu] (ID: 0x%02X): %.4f", l, i, m->GetSlaveId(),
           m->Get_Position());
    }
  }
  LOGI("Total motors: %zu, Buses: %zu", total_motors_, owned_controllers_.size());
  LOGI("=================================================");
  return true;
}

#ifdef USE_ROS
void MotorControlSystem::cmdCallback(const motor_ros::msg::Command::SharedPtr msg) {
  CommandFrame frame{};
  frame.count = total_motors_;

  const size_t n = std::min({total_motors_, msg->pos.size(), msg->vel.size(),
                             msg->tau.size(), msg->kp.size(), msg->kd.size()});
  for (size_t i = 0; i < n; ++i) {
    frame.cmds[i].q = static_cast<float>(msg->pos[i]);
    frame.cmds[i].dq = static_cast<float>(msg->vel[i]);
    frame.cmds[i].tau = static_cast<float>(msg->tau[i]);
    frame.cmds[i].kp = static_cast<float>(msg->kp[i]);
    frame.cmds[i].kd = static_cast<float>(msg->kd[i]);
  }
  cmd_buffer_.write(frame);
}

bool MotorControlSystem::waitAndPublishState(
    const rclcpp::Publisher<motor_ros::msg::State>::SharedPtr& pub,
    int timeout_ms) {
  if (sem_initialized_) {
    struct timespec abs_ts {};
    clock_gettime(CLOCK_MONOTONIC, &abs_ts);
    motor_rt::timespec_add_ns(abs_ts, static_cast<int64_t>(timeout_ms) * 1000000LL);
    while (sem_clockwait(&state_sem_, CLOCK_MONOTONIC, &abs_ts) == -1 && errno == EINTR) {
    }
  }

  if (!state_buffer_.try_read(pub_state_frame_)) {
    return false;
  }

  const size_t n = std::min(pub_state_frame_.count, motor_state_msg_.pos.size());
  for (size_t i = 0; i < n; ++i) {
    motor_state_msg_.pos[i] = pub_state_frame_.pos[i];
    motor_state_msg_.vel[i] = pub_state_frame_.vel[i];
    motor_state_msg_.tau[i] = pub_state_frame_.tau[i];
  }
  pub->publish(motor_state_msg_);
  return true;
}
#endif

void MotorControlSystem::controlStep() noexcept {
  cmd_buffer_.try_read(active_cmds_);

  for (size_t l = 0; l < num_runtime_legs_; ++l) {
    const RuntimeLeg& leg = runtime_legs_[l];
    for (size_t i = 0; i < leg.num_motors; ++i) {
      const RuntimeMotorSlot& slot = leg.motors[i];
      const MotorCommand& cmd = active_cmds_.cmds[slot.flat_index];
      const float dir = static_cast<float>(slot.direction);
      const float q_cmd = cmd.q * dir + slot.cmd_zero_offset;
      const float dq_cmd = cmd.dq * dir * slot.gear_ratio;
      const float tau_cmd = cmd.tau * dir * slot.inv_gear_ratio;

      slot.controller->control_mit(*slot.motor_ptr, cmd.kp, cmd.kd, q_cmd, dq_cmd, tau_cmd);
    }
  }
}

void MotorControlSystem::updateState(bool notify_publisher) noexcept {
  latest_state_frame_.count = total_motors_;
  ++latest_state_frame_.seq;

  for (size_t l = 0; l < num_runtime_legs_; ++l) {
    const RuntimeLeg& leg = runtime_legs_[l];
    for (size_t i = 0; i < leg.num_motors; ++i) {
      const RuntimeMotorSlot& slot = leg.motors[i];
      float pos = 0.0f;
      float vel = 0.0f;
      float tau = 0.0f;
      slot.motor_ptr->get_state(pos, vel, tau);

      const float dir = static_cast<float>(slot.direction);
      pos = pos * dir - slot.state_zero_offset;
      vel = vel * dir * slot.inv_gear_ratio;
      tau = tau * dir * slot.gear_ratio;

      latest_state_frame_.pos[slot.flat_index] = static_cast<double>(pos);
      latest_state_frame_.vel[slot.flat_index] = static_cast<double>(vel);
      latest_state_frame_.tau[slot.flat_index] = static_cast<double>(tau);
    }
  }

  state_buffer_.write(latest_state_frame_);
  if (notify_publisher && sem_initialized_) {
    sem_post(&state_sem_);
  }
}

RtLoopReport MotorControlSystem::runRtLoop(
    const RtLoopOptions& opts,
    std::atomic<bool>& stop_flag,
    motor_rt::JitterRecorder<4096>& jitter_out) noexcept {
  RtLoopReport report{};
  if (opts.lock_memory) {
    report.mlock_ok = motor_rt::configure_process_rt_memory(&report.mlock_errno);
  }
  report.rt_setup = motor_rt::configure_thread_rt(
      {"motor_rt_loop", SCHED_FIFO, opts.rt_priority, opts.rt_cpu});

  jitter_out.reset();

  struct timespec next_wakeup {};
  clock_gettime(CLOCK_MONOTONIC, &next_wakeup);

  size_t iter = 0;
  while (!stop_flag.load(std::memory_order_acquire)) {
    if (opts.max_iterations > 0 && iter >= opts.max_iterations) {
      break;
    }

    motor_rt::timespec_add_ns(next_wakeup, opts.period_ns);

    int sleep_rc = 0;
    do {
      sleep_rc = clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next_wakeup, nullptr);
    } while (sleep_rc == EINTR && !stop_flag.load(std::memory_order_acquire));

    if (stop_flag.load(std::memory_order_acquire)) {
      break;
    }

    struct timespec t_wake {};
    clock_gettime(CLOCK_MONOTONIC, &t_wake);
    const int64_t wakeup_jitter_ns = motor_rt::timespec_diff_ns(t_wake, next_wakeup);

    controlStep();
    updateState(true);

    struct timespec t_end {};
    clock_gettime(CLOCK_MONOTONIC, &t_end);
    const int64_t exec_ns = motor_rt::timespec_diff_ns(t_end, t_wake);

    jitter_out.record(wakeup_jitter_ns, exec_ns, opts.period_ns);

    if (wakeup_jitter_ns + exec_ns >= opts.period_ns) {
      next_wakeup = t_end;
    }

    ++iter;
  }

  return report;
}

void MotorControlSystem::wakePublisher() noexcept {
  if (sem_initialized_) {
    sem_post(&state_sem_);
  }
}

void MotorControlSystem::shutdown() {
  LOGI("Shutting down motor controllers...");
  for (auto& ctrl : owned_controllers_) {
    if (ctrl) {
      ctrl->disable();
    }
  }
  num_runtime_legs_ = 0;
  total_motors_ = 0;
  owned_controllers_.clear();
  owned_motors_.clear();
  owned_drivers_.clear();
  owned_transports_.clear();
  owned_serial_transports_.clear();
}

void MotorControlSystem::logDiagnostics() const {
  for (size_t i = 0; i < owned_controllers_.size(); ++i) {
    const auto& c = owned_controllers_[i];
    if (!c) continue;
    const auto tx_rt = c->tx_rt_result();
    const auto rx_rt = c->rx_rt_result();
    LOGI("BUS[%zu]: tx_sched=%s(prio=%d) rx_sched=%s(prio=%d) tx_drop=%lu tx_err=%lu rx_err=%lu unknown_id=%lu",
         i,
         tx_rt.active_policy == SCHED_FIFO ? "SCHED_FIFO" : "SCHED_OTHER",
         tx_rt.active_priority,
         rx_rt.active_policy == SCHED_FIFO ? "SCHED_FIFO" : "SCHED_OTHER",
         rx_rt.active_priority,
         static_cast<unsigned long>(c->tx_dropped_count()),
         static_cast<unsigned long>(c->tx_error_count()),
         static_cast<unsigned long>(c->rx_error_count()),
         static_cast<unsigned long>(c->unknown_id_count()));
  }
}

}  // namespace motor_app
