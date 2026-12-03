#include "dm_motor.hpp"

namespace motor {

DmMotorControl::DmMotorControl(sockcanpp::CanDriver *hscant_handler,
                               int rt_priority, int tx_cpu, int rx_cpu,
                               int64_t tx_pacing_ns)
    : hscant_handler_(hscant_handler),
      owned_transport_(hscant_handler),
      transport_(&owned_transport_),
      rt_priority_(rt_priority),
      tx_cpu_(tx_cpu),
      rx_cpu_(rx_cpu),
      tx_pacing_ns_(tx_pacing_ns) {
  for (auto &slot : fast_lookup_) {
    slot.store(nullptr, std::memory_order_relaxed);
  }
  start_threads();
}

DmMotorControl::DmMotorControl(ICanTransport *transport,
                               int rt_priority, int tx_cpu, int rx_cpu,
                               int64_t tx_pacing_ns)
    : hscant_handler_(nullptr),
      transport_(transport),
      rt_priority_(rt_priority),
      tx_cpu_(tx_cpu),
      rx_cpu_(rx_cpu),
      tx_pacing_ns_(tx_pacing_ns) {
  for (auto &slot : fast_lookup_) {
    slot.store(nullptr, std::memory_order_relaxed);
  }
  start_threads();
}

void DmMotorControl::start_threads() {
  stop_update_thread_.store(false, std::memory_order_release);
  update_thread_ = std::thread(&DmMotorControl::update_motor, this);
  recv_thread_ = std::thread([this]() {
    rx_rt_result_ = motor_rt::configure_thread_rt(
        {"can_rx", SCHED_FIFO, rt_priority_, rx_cpu_});
    while (!stop_update_thread_.load(std::memory_order_acquire)) {
      get_motor_data();
    }
  });
}

DmMotorControl::~DmMotorControl() {
  LOGW("DmMotorControl Exited (tx_dropped=%lu, tx_err=%lu, rx_err=%lu, unknown_id=%lu)",
       static_cast<unsigned long>(tx_dropped_count()),
       static_cast<unsigned long>(tx_error_count()),
       static_cast<unsigned long>(rx_error_count()),
       static_cast<unsigned long>(unknown_can_id_count()));

  const size_t n = motor_count_.load(std::memory_order_acquire);
  for (size_t i = 0; i < n; ++i) {
    if (motor_list_[i] != nullptr) {
      control_mit(*motor_list_[i], 0, 0, 0, 0, 0);
    }
  }

  stop_update_thread_.store(true, std::memory_order_release);
  send_queue_.shutdown();

  if (update_thread_.joinable()) {
    update_thread_.join();
  }
  if (recv_thread_.joinable()) {
    recv_thread_.join();
  }
}

void DmMotorControl::register_motor_fast(Motor *motor) noexcept {
  if (motor == nullptr) {
    return;
  }
  const size_t count = motor_count_.load(std::memory_order_relaxed);
  bool already_registered = false;
  for (size_t i = 0; i < count; ++i) {
    if (motor_list_[i] == motor) {
      already_registered = true;
      break;
    }
  }
  if (!already_registered && count < kMaxMotorsPerBus) {
    motor_list_[count] = motor;
    motor_count_.store(count + 1, std::memory_order_release);
  }
  const Motor_id slave_id = motor->GetSlaveId();
  const Motor_id master_id = motor->GetMasterId();
  if (slave_id < kMaxFastCanId) {
    fast_lookup_[slave_id].store(motor, std::memory_order_release);
  }
  if (master_id < kMaxFastCanId) {
    fast_lookup_[master_id].store(motor, std::memory_order_release);
  }
}

Motor *DmMotorControl::find_motor_fast(Motor_id id) const noexcept {
  if (id < kMaxFastCanId) {
    return fast_lookup_[id].load(std::memory_order_acquire);
  }
  const size_t count = motor_count_.load(std::memory_order_acquire);
  for (size_t i = 0; i < count; ++i) {
    Motor *m = motor_list_[i];
    if (m != nullptr && (m->GetSlaveId() == id || m->GetMasterId() == id)) {
      return m;
    }
  }
  return nullptr;
}

void DmMotorControl::enable() {
  const size_t n = motor_count_.load(std::memory_order_acquire);
  for (size_t idx = 0; idx < n; ++idx) {
    Motor *m = motor_list_[idx];
    if (m == nullptr) continue;
    for (int i = 0; i < 5; i++) {
      control_cmd(m->GetSlaveId(), 0xFC);
      motor_rt::sleep_relative_ns(500000);
    }
    motor_rt::sleep_relative_ns(500000);
  }
}

void DmMotorControl::refresh_motor_status(const Motor &motor) {
  Can_Send_Frame send_data;
  const uint32_t id = 0x7FF;
  const uint8_t can_low = motor.GetSlaveId() & 0xff;
  const uint8_t can_high = (motor.GetSlaveId() >> 8) & 0xff;
  const uint8_t data_buf[8] = {can_low, can_high, 0xCC, 0x00,
                               0x00,    0x00,     0x00, 0x00};
  send_data.modify(id, data_buf);
  if (!send_queue_.try_push(send_data)) {
    tx_dropped_.fetch_add(1, std::memory_order_relaxed);
  }
}

void DmMotorControl::refresh_allmotor_status() {
  Can_Send_Frame send_data;
  const uint32_t id = 0x7FF;
  const size_t n = motor_count_.load(std::memory_order_acquire);
  for (size_t idx = 0; idx < n; ++idx) {
    const Motor *motor = motor_list_[idx];
    if (motor == nullptr) continue;
    const uint8_t can_low = motor->GetSlaveId() & 0xff;
    const uint8_t can_high = (motor->GetSlaveId() >> 8) & 0xff;
    const uint8_t data_buf[8] = {can_low, can_high, 0xCC, 0x00,
                                 0x00,    0x00,     0x00, 0x00};
    send_data.modify(id, data_buf);
    if (!send_queue_.try_push(send_data)) {
      tx_dropped_.fetch_add(1, std::memory_order_relaxed);
    }
  }
}

void DmMotorControl::disable() {
  const size_t n = motor_count_.load(std::memory_order_acquire);
  for (size_t idx = 0; idx < n; ++idx) {
    Motor *m = motor_list_[idx];
    if (m == nullptr) continue;
    for (int i = 0; i < 10; i++) {
      control_cmd(m->GetSlaveId(), 0xFD);
      motor_rt::sleep_relative_ns(500000);
    }
  }
}

void DmMotorControl::set_zero_position() {
  const size_t n = motor_count_.load(std::memory_order_acquire);
  for (size_t idx = 0; idx < n; ++idx) {
    Motor *m = motor_list_[idx];
    if (m != nullptr) {
      control_cmd(m->GetSlaveId(), 0xFE);
    }
  }
}

void DmMotorControl::control_mit(Motor &motor, float kp, float kd, float q,
                                 float dq, float tau) noexcept {
  auto float_to_uint = [](float x, float xmin, float xmax,
                          uint8_t bits) noexcept -> uint16_t {
    if (x < xmin) x = xmin;
    if (x > xmax) x = xmax;
    const float span = xmax - xmin;
    const float data_norm = (x - xmin) / span;
    return static_cast<uint16_t>(data_norm * ((1u << bits) - 1u));
  };

  const Motor_id id = motor.GetSlaveId();
  Motor *m = find_motor_fast(id);
  if (m == nullptr) {
    unknown_can_id_.fetch_add(1, std::memory_order_relaxed);
    return;
  }

  const Limit_param &lp = m->get_limit_param();
  const uint16_t kp_uint = float_to_uint(kp, 0.0f, lp.KP_MAX, 12);
  const uint16_t kd_uint = float_to_uint(kd, 0.0f, lp.KD_MAX, 12);
  const uint16_t q_uint = float_to_uint(q, -lp.Q_MAX, lp.Q_MAX, 16);
  const uint16_t dq_uint = float_to_uint(dq, -lp.DQ_MAX, lp.DQ_MAX, 12);
  const uint16_t tau_uint = float_to_uint(tau, -lp.TAU_MAX, lp.TAU_MAX, 12);

  uint8_t data_buf[8];
  data_buf[0] = (q_uint >> 8) & 0xff;
  data_buf[1] = q_uint & 0xff;
  data_buf[2] = dq_uint >> 4;
  data_buf[3] = ((dq_uint & 0xf) << 4) | ((kp_uint >> 8) & 0xf);
  data_buf[4] = kp_uint & 0xff;
  data_buf[5] = kd_uint >> 4;
  data_buf[6] = ((kd_uint & 0xf) << 4) | ((tau_uint >> 8) & 0xf);
  data_buf[7] = tau_uint & 0xff;

  Can_Send_Frame send_data;
  send_data.modify(id, data_buf);
  if (!send_queue_.try_push(send_data)) {
    tx_dropped_.fetch_add(1, std::memory_order_relaxed);
  }
}

void DmMotorControl::control_pos_vel(Motor &DM_Motor, float pos, float vel) noexcept {
  Motor_id id = DM_Motor.GetSlaveId();
  if (find_motor_fast(id) == nullptr) {
    unknown_can_id_.fetch_add(1, std::memory_order_relaxed);
    return;
  }
  uint8_t data_buf[8]{};
  std::memcpy(data_buf, &pos, sizeof(float));
  std::memcpy(data_buf + 4, &vel, sizeof(float));
  id += POS_MODE;

  Can_Send_Frame send_data;
  send_data.modify(id, data_buf);
  if (!send_queue_.try_push(send_data)) {
    tx_dropped_.fetch_add(1, std::memory_order_relaxed);
  }
}

void DmMotorControl::control_vel(Motor &DM_Motor, float vel) noexcept {
  Motor_id id = DM_Motor.GetSlaveId();
  if (find_motor_fast(id) == nullptr) {
    unknown_can_id_.fetch_add(1, std::memory_order_relaxed);
    return;
  }
  uint8_t data_buf[8]{};
  std::memcpy(data_buf, &vel, sizeof(float));
  id += SPEED_MODE;

  Can_Send_Frame send_data;
  send_data.modify(id, data_buf);
  if (!send_queue_.try_push(send_data)) {
    tx_dropped_.fetch_add(1, std::memory_order_relaxed);
  }
}

void DmMotorControl::addMotor(
    std::initializer_list<std::shared_ptr<Motor>> Motor_list) {
  for (const auto &motor : Motor_list) {
    motors_.insert({motor->GetSlaveId(), motor});
    motors_.insert({motor->GetMasterId(), motor});
    register_motor_fast(motor.get());
  }
  disable();
}

void DmMotorControl::addMotor(
    const std::vector<std::shared_ptr<Motor>> &Motor_list) {
  for (const auto &motor : Motor_list) {
    motors_.insert({motor->GetSlaveId(), motor});
    motors_.insert({motor->GetMasterId(), motor});
    register_motor_fast(motor.get());
  }
  disable();
}

void DmMotorControl::changeMotorLimit(Motor &DM_Motor, float P_MAX, float Q_MAX,
                                      float T_MAX) {
  limit_param[DM_Motor.GetMotorType()] = {P_MAX, Q_MAX, T_MAX};
}

void DmMotorControl::control_cmd(Motor_id id, uint8_t cmd) noexcept {
  struct can_frame frame {};
  frame.can_id = id;
  frame.can_dlc = 8;
  std::memset(frame.data, 0xff, 7);
  frame.data[7] = cmd;
  if (transport_ != nullptr) {
    if (!transport_->send_frame(frame)) {
      tx_send_errors_.fetch_add(1, std::memory_order_relaxed);
    }
  }
}

void DmMotorControl::update_motor() {
  tx_rt_result_ = motor_rt::configure_thread_rt(
      {"can_tx", SCHED_FIFO, rt_priority_, tx_cpu_});

  while (!stop_update_thread_.load(std::memory_order_acquire) ||
         !send_queue_.empty()) {
    Can_Send_Frame frame;
    if (send_queue_.pop_wait(frame, 20)) {
      struct can_frame can_frame {};
      can_frame.can_id = frame.canId;
      can_frame.can_dlc = 8;
      std::memcpy(can_frame.data, frame.data, 8);
      if (transport_ != nullptr) {
        if (!transport_->send_frame(can_frame)) {
          tx_send_errors_.fetch_add(1, std::memory_order_relaxed);
        }
      }
      if (tx_pacing_ns_ > 0) {
        motor_rt::sleep_relative_ns(tx_pacing_ns_);
      }
    }
  }
}

void DmMotorControl::write() {
  for (const auto &m : act_data_) {
    Motor *it = find_motor_fast(static_cast<Motor_id>(m.first));
    if (it != nullptr) {
      control_mit(*it, static_cast<float>(m.second.kp),
                  static_cast<float>(m.second.kd),
                  static_cast<float>(m.second.cmd_pos),
                  static_cast<float>(m.second.cmd_vel),
                  static_cast<float>(m.second.cmd_effort));
    }
  }
}

void DmMotorControl::read() {
  for (auto &m : act_data_) {
    Motor *it = find_motor_fast(static_cast<Motor_id>(m.first));
    if (it != nullptr) {
      float q = 0.0f, dq = 0.0f, tau = 0.0f;
      it->get_state(q, dq, tau);
      m.second.pos = q;
      m.second.vel = dq;
      m.second.effort = tau;
    }
  }
}

void DmMotorControl::process_rx_frame(const struct can_frame &frame) noexcept {
  if ((frame.can_id & CAN_ERR_FLAG) != 0u) {
    rx_error_frames_.fetch_add(1, std::memory_order_relaxed);
    return;
  }

  const Motor_id can_id = frame.can_id & CAN_ERR_MASK;
  Motor *m = find_motor_fast(can_id);
  if (m == nullptr) {
    unknown_can_id_.fetch_add(1, std::memory_order_relaxed);
    return;
  }

  auto uint_to_float = [](uint16_t x, float xmin, float xmax,
                          uint8_t bits) noexcept -> float {
    const float span = xmax - xmin;
    const float data_norm = static_cast<float>(x) / ((1u << bits) - 1u);
    return data_norm * span + xmin;
  };

  const uint8_t *data = frame.data;
  const uint16_t q_uint = (static_cast<uint16_t>(data[1]) << 8) | data[2];
  const uint16_t dq_uint = (static_cast<uint16_t>(data[3]) << 4) | (data[4] >> 4);
  const uint16_t tau_uint = (static_cast<uint16_t>(data[4] & 0xf) << 8) | data[5];

  const Limit_param &lp = m->get_limit_param();
  const float receive_q = uint_to_float(q_uint, -lp.Q_MAX, lp.Q_MAX, 16);
  const float receive_dq = uint_to_float(dq_uint, -lp.DQ_MAX, lp.DQ_MAX, 12);
  const float receive_tau = uint_to_float(tau_uint, -lp.TAU_MAX, lp.TAU_MAX, 12);

  m->receive_data(receive_q, receive_dq, receive_tau);
}

void DmMotorControl::get_motor_data() {
  if (transport_ == nullptr) {
    return;
  }

  struct can_frame frame {};
  if (transport_->wait_and_read_frame(frame, 1) <= 0) {
    return;
  }
  process_rx_frame(frame);

  while (!stop_update_thread_.load(std::memory_order_relaxed) &&
         transport_->read_frame_nonblocking(frame) == 1) {
    process_rx_frame(frame);
  }
}

}  // namespace motor
