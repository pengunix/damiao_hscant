#include "unitree_motor.hpp"

#include <asm/ioctls.h>
#include <asm/termbits.h>
#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstring>
#include <fcntl.h>
#include <linux/serial.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <unistd.h>

namespace motor {

const uint32_t UnitreeProtocol::kCrc32Table[256] = {
    0x00000000, 0x04C11DB7, 0x09823B6E, 0x0D4326D9, 0x130476DC, 0x17C56B6B, 0x1A864DB2, 0x1E475005,
    0x2608EDB8, 0x22C9F00F, 0x2F8AD6D6, 0x2B4BCB61, 0x350C9B64, 0x31CD86D3, 0x3C8EA00A, 0x384FBDBD,
    0x4C11DB70, 0x48D0C6C7, 0x4593E01E, 0x4152FDA9, 0x5F15ADAC, 0x5BD4B01B, 0x569796C2, 0x52568B75,
    0x6A1936C8, 0x6ED82B7F, 0x639B0DA6, 0x675A1011, 0x791D4014, 0x7DDC5DA3, 0x709F7B7A, 0x745E66CD,
    0x9823B6E0, 0x9CE2AB57, 0x91A18D8E, 0x95609039, 0x8B27C03C, 0x8FE6DD8B, 0x82A5FB52, 0x8664E6E5,
    0xBE2B5B58, 0xBAEA46EF, 0xB7A96036, 0xB3687D81, 0xAD2F2D84, 0xA9EE3033, 0xA4AD16EA, 0xA06C0B5D,
    0xD4326D90, 0xD0F37027, 0xDDB056FE, 0xD9714B49, 0xC7361B4C, 0xC3F706FB, 0xCEB42022, 0xCA753D95,
    0xF23A8028, 0xF6FB9D9F, 0xFBB8BB46, 0xFF79A6F1, 0xE13EF6F4, 0xE5FFEB43, 0xE8BCCD9A, 0xEC7DD02D,
    0x34867077, 0x30476DC0, 0x3D044B19, 0x39C556AE, 0x278206AB, 0x23431B1C, 0x2E003DC5, 0x2AC12072,
    0x128E9DCF, 0x164F8078, 0x1B0CA6A1, 0x1FCDBB16, 0x018AEB13, 0x054BF6A4, 0x0808D07D, 0x0CC9CDCA,
    0x7897AB07, 0x7C56B6B0, 0x71159069, 0x75D48DDE, 0x6B93DDDB, 0x6F52C06C, 0x6211E6B5, 0x66D0FB02,
    0x5E9F46BF, 0x5A5E5B08, 0x571D7DD1, 0x53DC6066, 0x4D9B3063, 0x495A2DD4, 0x44190B0D, 0x40D816BA,
    0xACA5C697, 0xA864DB20, 0xA527FDF9, 0xA1E6E04E, 0xBFA1B04B, 0xBB60ADFC, 0xB6238B25, 0xB2E29692,
    0x8AAD2B2F, 0x8E6C3698, 0x832F1041, 0x87EE0DF6, 0x99A95DF3, 0x9D684044, 0x902B669D, 0x94EA7B2A,
    0xE0B41DE7, 0xE4750050, 0xE9362689, 0xEDF73B3E, 0xF3B06B3B, 0xF771768C, 0xFA325055, 0xFEF34DE2,
    0xC6BCF05F, 0xC27DEDE8, 0xCF3ECB31, 0xCBFFD686, 0xD5B88683, 0xD1799B34, 0xDC3ABDED, 0xD8FBA05A,
    0x690CE0EE, 0x6DCDFD59, 0x608EDB80, 0x644FC637, 0x7A089632, 0x7EC98B85, 0x738AAD5C, 0x774BB0EB,
    0x4F040D56, 0x4BC510E1, 0x46863638, 0x42472B8F, 0x5C007B8A, 0x58C1663D, 0x558240E4, 0x51435D53,
    0x251D3B9E, 0x21DC2629, 0x2C9F00F0, 0x285E1D47, 0x36194D42, 0x32D850F5, 0x3F9B762C, 0x3B5A6B9B,
    0x0315D626, 0x07D4CB91, 0x0A97ED48, 0x0E56F0FF, 0x1011A0FA, 0x14D0BD4D, 0x19939B94, 0x1D528623,
    0xF12F560E, 0xF5EE4BB9, 0xF8AD6D60, 0xFC6C70D7, 0xE22B20D2, 0xE6EA3D65, 0xEBA91BBC, 0xEF68060B,
    0xD727BBB6, 0xD3E6A601, 0xDEA580D8, 0xDA649D6F, 0xC423CD6A, 0xC0E2D0DD, 0xCDA1F604, 0xC960EBB3,
    0xBD3E8D7E, 0xB9FF90C9, 0xB4BCB610, 0xB07DABA7, 0xAE3AFBA2, 0xAAFBE615, 0xA7B8C0CC, 0xA379DD7B,
    0x9B3660C6, 0x9FF77D71, 0x92B45BA8, 0x9675461F, 0x8832161A, 0x8CF30BAD, 0x81B02D74, 0x857130C3,
    0x5D8A9099, 0x594B8D2E, 0x5408ABF7, 0x50C9B640, 0x4E8EE645, 0x4A4FFBF2, 0x470CDD2B, 0x43CDC09C,
    0x7B827D21, 0x7F436096, 0x7200464F, 0x76C15BF8, 0x68860BFD, 0x6C47164A, 0x61043093, 0x65C52D24,
    0x119B4BE9, 0x155A565E, 0x18197087, 0x1CD86D30, 0x029F3D35, 0x065E2082, 0x0B1D065B, 0x0FDC1BEC,
    0x3793A651, 0x3352BBE6, 0x3E119D3F, 0x3AD08088, 0x2497D08D, 0x2056CD3A, 0x2D15EBE3, 0x29D4F654,
    0xC5A92679, 0xC1683BCE, 0xCC2B1D17, 0xC8EA00A0, 0xD6AD50A5, 0xD26C4D12, 0xDF2F6BCB, 0xDBEE767C,
    0xE3A1CBC1, 0xE760D676, 0xEA23F0AF, 0xEEE2ED18, 0xF0A5BD1D, 0xF464A0AA, 0xF9278673, 0xFDE69BC4,
    0x89B8FD09, 0x8D79E0BE, 0x803AC667, 0x84FBDBD0, 0x9ABC8BD5, 0x9E7D9662, 0x933EB0BB, 0x97FFAD0C,
    0xAFB010B1, 0xAB710D06, 0xA6322BDF, 0xA2F33668, 0xBCB4666D, 0xB8757BDA, 0xB5365D03, 0xB1F740B4};

namespace {

inline float clamp_f(float value, float min_val, float max_val) noexcept {
  return std::max(min_val, std::min(max_val, value));
}

inline int16_t clamp_i16(double value) noexcept {
  const double clamped = std::max(-32768.0, std::min(32767.0, value));
  return static_cast<int16_t>(clamped);
}

inline int32_t clamp_i32(double value) noexcept {
  const double clamped = std::max(-2147483648.0, std::min(2147483647.0, value));
  return static_cast<int32_t>(clamped);
}

}  // namespace

uint32_t UnitreeProtocol::calculate_crc32(const uint8_t* data, size_t len) noexcept {
  uint32_t crc = 0xFFFFFFFFu;
  size_t i = 0;
  while (i + 3 < len) {
    const uint8_t b0 = data[i + 3];
    const uint8_t b1 = data[i + 2];
    const uint8_t b2 = data[i + 1];
    const uint8_t b3 = data[i];

    crc = kCrc32Table[(crc >> 24) ^ b0] ^ ((crc << 8) & 0xFFFFFFFFu);
    crc = kCrc32Table[(crc >> 24) ^ b1] ^ ((crc << 8) & 0xFFFFFFFFu);
    crc = kCrc32Table[(crc >> 24) ^ b2] ^ ((crc << 8) & 0xFFFFFFFFu);
    crc = kCrc32Table[(crc >> 24) ^ b3] ^ ((crc << 8) & 0xFFFFFFFFu);
    i += 4;
  }
  return crc;
}

void UnitreeProtocol::build_control_packet(
    uint8_t motor_id, uint8_t mode, bool timeout,
    float torque, float speed, float position, float kp, float kd,
    std::array<uint8_t, kTxPacketSize>& out) noexcept {
  motor_id = std::min<uint8_t>(motor_id, 15);
  mode = std::min<uint8_t>(mode, 1);
  const uint8_t timeout_bit = timeout ? 1 : 0;

  kp = clamp_f(kp, 0.0f, 410.725243f);
  kd = clamp_f(kd, 0.0f, 102.681311f);
  torque = clamp_f(torque, -162.133333f, 162.128385f);
  speed = clamp_f(speed, -253.972964f, 253.965213f);
  position = clamp_f(position, -32508.539391f, 32508.539376f);

  const uint8_t mode_byte = static_cast<uint8_t>(
      (motor_id & 0x0F) | ((mode & 0x07) << 4) | ((timeout_bit & 0x01) << 7));

  const int16_t k_pos_val = clamp_i16(std::round(kp / (kRatio * kRatio) * 12800.0));
  const int16_t k_spd_val = clamp_i16(std::round(kd / (kRatio * kRatio) * 51200.0));
  const int32_t pos_des_val = clamp_i32(std::round(position * kRatio * 32768.0 / kPi / 2.0));
  const int16_t spd_des_val = clamp_i16(std::round(speed * kRatio * 64.0 / kPi / 2.0));
  const int16_t tor_des_val = clamp_i16(std::round(torque / kRatio * 2560.0));

  out[0] = 0xFE;
  out[1] = 0xEE;
  out[2] = mode_byte;
  out[3] = 0x00;
  std::memcpy(&out[4], &tor_des_val, 2);
  std::memcpy(&out[6], &spd_des_val, 2);
  std::memcpy(&out[8], &pos_des_val, 4);
  std::memcpy(&out[12], &k_pos_val, 2);
  std::memcpy(&out[14], &k_spd_val, 2);

  const uint32_t crc = calculate_crc32(out.data(), 16);
  std::memcpy(&out[16], &crc, 4);
}

void UnitreeProtocol::build_clear_packet(
    uint8_t motor_id, std::array<uint8_t, kTxPacketSize>& out) noexcept {
  motor_id = std::min<uint8_t>(motor_id, 15);
  const uint8_t mode_byte = static_cast<uint8_t>((motor_id & 0x0F) | ((6 & 0x07) << 4));
  const int16_t tor_des_val = -256;

  out.fill(0);
  out[0] = 0xFE;
  out[1] = 0xEE;
  out[2] = mode_byte;
  out[3] = 0x00;
  std::memcpy(&out[4], &tor_des_val, 2);

  const uint32_t crc = calculate_crc32(out.data(), 16);
  std::memcpy(&out[16], &crc, 4);
}

void UnitreeProtocol::build_reset_packet(
    uint8_t motor_id, std::array<uint8_t, kTxPacketSize>& out) noexcept {
  motor_id = std::min<uint8_t>(motor_id, 15);
  const uint8_t mode_byte = static_cast<uint8_t>((motor_id & 0x0F) | ((7 & 0x07) << 4));

  out.fill(0);
  out[0] = 0xFE;
  out[1] = 0xEE;
  out[2] = mode_byte;
  out[3] = 0x00;

  const uint32_t crc = calculate_crc32(out.data(), 16);
  std::memcpy(&out[16], &crc, 4);
}

bool UnitreeProtocol::parse_feedback_packet(const uint8_t* data, size_t len,
                                            UnitreeFeedback& out) noexcept {
  if (data == nullptr || len != kRxPacketSize) {
    return false;
  }
  if (data[0] != 0xFC || data[1] != 0xEE) {
    return false;
  }

  uint32_t crc_received = 0;
  std::memcpy(&crc_received, &data[22], 4);
  const uint32_t crc_computed = calculate_crc32(&data[2], 20);
  if (crc_received != crc_computed) {
    return false;
  }

  const uint8_t mode_byte = data[2];
  out.motor_id = mode_byte & 0x0F;
  out.mode = (mode_byte >> 4) & 0x07;
  out.timeout = (mode_byte >> 7) & 0x01;
  out.temp_driver = static_cast<int8_t>(data[3]);
  out.temp_winding = data[4];
  out.voltage = static_cast<float>(data[5]) / 2.0f;

  int16_t torque_raw = 0;
  int16_t speed_raw = 0;
  int32_t pos_raw = 0;
  std::memcpy(&torque_raw, &data[6], 2);
  std::memcpy(&speed_raw, &data[8], 2);
  std::memcpy(&pos_raw, &data[10], 4);
  std::memcpy(&out.error_code, &data[14], 4);

  uint16_t res_exflag = 0;
  std::memcpy(&res_exflag, &data[18], 2);
  out.warning_code = static_cast<uint8_t>((res_exflag >> 13) & 0x07);

  out.torque = static_cast<float>(static_cast<double>(torque_raw) / 2560.0 * kRatio);
  out.speed = static_cast<float>((static_cast<double>(speed_raw) / 64.0) * 2.0 * kPi / kRatio);
  out.position = static_cast<float>(2.0 * kPi * static_cast<double>(pos_raw) / 32768.0 / kRatio);

  return true;
}

LinuxSerialTransport::~LinuxSerialTransport() noexcept {
  close();
}

bool LinuxSerialTransport::open(const char* port, int baudrate) noexcept {
  close();
  if (port == nullptr || port[0] == '\0') {
    return false;
  }

  const size_t plen = std::min(std::strlen(port), sizeof(port_name_) - 1);
  std::memcpy(port_name_, port, plen);
  port_name_[plen] = '\0';

  fd_ = ::open(port, O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
  if (fd_ < 0) {
    return false;
  }

  struct termios2 tio {};
  if (::ioctl(fd_, TCGETS2, &tio) != 0) {
    close();
    return false;
  }

  tio.c_cflag &= ~static_cast<tcflag_t>(PARENB | CSTOPB | CSIZE | CRTSCTS | CBAUD);
  tio.c_cflag |= static_cast<tcflag_t>(CS8 | CLOCAL | CREAD | BOTHER);
  tio.c_iflag &= ~static_cast<tcflag_t>(
      IXON | IXOFF | IXANY | ICRNL | INLCR | IGNCR | ISTRIP | INPCK | PARMRK | BRKINT | IGNBRK);
  tio.c_oflag &= ~static_cast<tcflag_t>(OPOST);
  tio.c_lflag &= ~static_cast<tcflag_t>(ICANON | ECHO | ECHOE | ECHOK | ECHONL | ISIG | IEXTEN);
  tio.c_cc[VMIN] = 0;
  tio.c_cc[VTIME] = 0;
  tio.c_ispeed = static_cast<speed_t>(baudrate);
  tio.c_ospeed = static_cast<speed_t>(baudrate);

  if (::ioctl(fd_, TCSETS2, &tio) != 0) {
    close();
    return false;
  }

  low_latency_enabled_ = false;
  struct serial_struct ser {};
  if (::ioctl(fd_, TIOCGSERIAL, &ser) == 0) {
    ser.flags |= ASYNC_LOW_LATENCY;
    if (::ioctl(fd_, TIOCSSERIAL, &ser) == 0) {
      low_latency_enabled_ = true;
    }
  }

  ::ioctl(fd_, TCFLSH, TCIOFLUSH);
  return true;
}

void LinuxSerialTransport::close() noexcept {
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
  low_latency_enabled_ = false;
}

bool LinuxSerialTransport::write_all(const uint8_t* data, size_t len) noexcept {
  if (fd_ < 0 || data == nullptr) {
    return false;
  }
  size_t sent = 0;
  while (sent < len) {
    const ssize_t n = ::write(fd_, data + sent, len - sent);
    if (n > 0) {
      sent += static_cast<size_t>(n);
      continue;
    }
    if (n < 0 && errno == EINTR) {
      continue;
    }
    if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
      struct pollfd pfd {};
      pfd.fd = fd_;
      pfd.events = POLLOUT;
      const int rc = ::poll(&pfd, 1, 5);
      if (rc > 0 && (pfd.revents & POLLOUT) != 0) {
        continue;
      }
    }
    return false;
  }
  return true;
}

int LinuxSerialTransport::wait_and_read(uint8_t* buf, size_t max_len, int timeout_ms) noexcept {
  if (fd_ < 0 || buf == nullptr || max_len == 0) {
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
  return read_nonblocking(buf, max_len);
}

int LinuxSerialTransport::read_nonblocking(uint8_t* buf, size_t max_len) noexcept {
  if (fd_ < 0 || buf == nullptr || max_len == 0) {
    return -1;
  }
  for (;;) {
    const ssize_t n = ::read(fd_, buf, max_len);
    if (n > 0) {
      return static_cast<int>(n);
    }
    if (n == 0) {
      return 0;
    }
    if (errno == EINTR) {
      continue;
    }
    if (errno == EAGAIN || errno == EWOULDBLOCK) {
      return 0;
    }
    return -1;
  }
}

UnitreeMotorControl::UnitreeMotorControl(const std::string& port, int baudrate,
                                         int rt_priority, int tx_cpu, int rx_cpu,
                                         int64_t tx_pacing_ns)
    : transport_(&owned_transport_),
      rt_priority_(rt_priority),
      tx_cpu_(tx_cpu),
      rx_cpu_(rx_cpu),
      tx_pacing_ns_(tx_pacing_ns) {
  for (auto& slot : fast_lookup_) {
    slot.store(nullptr, std::memory_order_relaxed);
  }
  connected_ = owned_transport_.open(port.c_str(), baudrate);
  if (!connected_) {
    LOGE("UnitreeMotorControl failed to open serial port %s at %d bps",
         port.c_str(), baudrate);
  } else {
    LOGI("UnitreeMotorControl opened serial port %s at %d bps (ASYNC_LOW_LATENCY=%s)",
         port.c_str(), baudrate,
         owned_transport_.low_latency_enabled() ? "ON" : "unsupported/off");
  }
  start_threads();
}

UnitreeMotorControl::UnitreeMotorControl(ISerialTransport* transport,
                                         int rt_priority, int tx_cpu, int rx_cpu,
                                         int64_t tx_pacing_ns)
    : transport_(transport),
      connected_(transport != nullptr && transport->is_open()),
      rt_priority_(rt_priority),
      tx_cpu_(tx_cpu),
      rx_cpu_(rx_cpu),
      tx_pacing_ns_(tx_pacing_ns) {
  for (auto& slot : fast_lookup_) {
    slot.store(nullptr, std::memory_order_relaxed);
  }
  start_threads();
}

void UnitreeMotorControl::start_threads() {
  stop_threads_.store(false, std::memory_order_release);
  tx_thread_ = std::thread(&UnitreeMotorControl::tx_loop, this);
  rx_thread_ = std::thread(&UnitreeMotorControl::rx_loop, this);
}

UnitreeMotorControl::~UnitreeMotorControl() {
  LOGW("UnitreeMotorControl Exited (tx_dropped=%lu, tx_err=%lu, rx_err=%lu, crc_err=%lu, unknown_id=%lu)",
       static_cast<unsigned long>(tx_dropped_count()),
       static_cast<unsigned long>(tx_error_count()),
       static_cast<unsigned long>(rx_error_count()),
       static_cast<unsigned long>(rx_crc_error_count()),
       static_cast<unsigned long>(unknown_id_count()));

  disable();

  stop_threads_.store(true, std::memory_order_release);
  send_queue_.shutdown();

  if (tx_thread_.joinable()) {
    tx_thread_.join();
  }
  if (rx_thread_.joinable()) {
    rx_thread_.join();
  }
  if (transport_ == &owned_transport_) {
    owned_transport_.close();
  }
}

void UnitreeMotorControl::addMotor(const std::vector<std::shared_ptr<Motor>>& motor_list) {
  for (const auto& m : motor_list) {
    if (!m) continue;
    const uint32_t id = m->GetSlaveId();
    if (id >= kMaxUnitreeId) {
      LOGE("Unitree/IM6014 motor ID %u out of range (0..15)", id);
      continue;
    }
    if (fast_lookup_[id].load(std::memory_order_relaxed) != nullptr) {
      continue;
    }
    owned_motors_.push_back(m);
    const size_t count = motor_count_.load(std::memory_order_relaxed);
    if (count < kMaxUnitreeId) {
      motor_list_[count] = m.get();
      motor_count_.store(count + 1, std::memory_order_release);
    }
    fast_lookup_[id].store(m.get(), std::memory_order_release);
  }
  disable();
}

Motor* UnitreeMotorControl::find_motor(uint8_t id) const noexcept {
  if (id < kMaxUnitreeId) {
    return fast_lookup_[id].load(std::memory_order_acquire);
  }
  return nullptr;
}

bool UnitreeMotorControl::send_immediate(
    const std::array<uint8_t, UnitreeProtocol::kTxPacketSize>& pkt) noexcept {
  if (transport_ == nullptr || !transport_->is_open()) {
    return false;
  }
  if (!transport_->write_all(pkt.data(), pkt.size())) {
    tx_errors_.fetch_add(1, std::memory_order_relaxed);
    return false;
  }
  return true;
}

void UnitreeMotorControl::enable() {
  const size_t n = motor_count_.load(std::memory_order_acquire);
  std::array<uint8_t, UnitreeProtocol::kTxPacketSize> pkt{};
  for (size_t idx = 0; idx < n; ++idx) {
    Motor* m = motor_list_[idx];
    if (m == nullptr) continue;
    UnitreeProtocol::build_control_packet(
        static_cast<uint8_t>(m->GetSlaveId()), 1, true, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, pkt);
    for (int i = 0; i < 3; ++i) {
      send_immediate(pkt);
      motor_rt::sleep_relative_ns(500000);
    }
  }
}

void UnitreeMotorControl::disable() {
  const size_t n = motor_count_.load(std::memory_order_acquire);
  std::array<uint8_t, UnitreeProtocol::kTxPacketSize> pkt{};
  for (size_t idx = 0; idx < n; ++idx) {
    Motor* m = motor_list_[idx];
    if (m == nullptr) continue;
    UnitreeProtocol::build_control_packet(
        static_cast<uint8_t>(m->GetSlaveId()), 0, false, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, pkt);
    for (int i = 0; i < 3; ++i) {
      send_immediate(pkt);
      motor_rt::sleep_relative_ns(500000);
    }
  }
}

bool UnitreeMotorControl::clear_fault(uint8_t motor_id) noexcept {
  std::array<uint8_t, UnitreeProtocol::kTxPacketSize> pkt{};
  UnitreeProtocol::build_clear_packet(motor_id, pkt);
  return send_immediate(pkt);
}

bool UnitreeMotorControl::reset_motor(uint8_t motor_id) noexcept {
  std::array<uint8_t, UnitreeProtocol::kTxPacketSize> pkt{};
  UnitreeProtocol::build_reset_packet(motor_id, pkt);
  return send_immediate(pkt);
}

void UnitreeMotorControl::control_mit(Motor& motor, float kp, float kd, float q,
                                      float dq, float tau) noexcept {
  const uint32_t id = motor.GetSlaveId();
  if (id >= kMaxUnitreeId || find_motor(static_cast<uint8_t>(id)) == nullptr) {
    unknown_id_.fetch_add(1, std::memory_order_relaxed);
    return;
  }

  UnitreeTxPacket pkt{};
  UnitreeProtocol::build_control_packet(
      static_cast<uint8_t>(id), 1, true, tau, dq, q, kp, kd, pkt.bytes);

  if (!send_queue_.try_push(pkt)) {
    tx_dropped_.fetch_add(1, std::memory_order_relaxed);
  }
}

void UnitreeMotorControl::tx_loop() {
  tx_rt_result_ = motor_rt::configure_thread_rt(
      {"rs485_tx", SCHED_FIFO, rt_priority_, tx_cpu_});

  while (!stop_threads_.load(std::memory_order_acquire) || !send_queue_.empty()) {
    UnitreeTxPacket pkt{};
    if (send_queue_.pop_wait(pkt, 20)) {
      if (transport_ != nullptr && transport_->is_open()) {
        if (!transport_->write_all(pkt.bytes.data(), pkt.bytes.size())) {
          tx_errors_.fetch_add(1, std::memory_order_relaxed);
        }
      }
      if (tx_pacing_ns_ > 0) {
        motor_rt::sleep_relative_ns(tx_pacing_ns_);
      }
    }
  }
}

void UnitreeMotorControl::rx_loop() {
  rx_rt_result_ = motor_rt::configure_thread_rt(
      {"rs485_rx", SCHED_FIFO, rt_priority_, rx_cpu_});

  while (!stop_threads_.load(std::memory_order_acquire)) {
    if (transport_ == nullptr || !transport_->is_open()) {
      motor_rt::sleep_relative_ns(5000000);
      continue;
    }

    const size_t space = kRxBufCap - rx_len_;
    if (space == 0) {
      rx_len_ = 0;
    }
    const int n = transport_->wait_and_read(rx_buf_.data() + rx_len_, kRxBufCap - rx_len_, 1);
    if (n > 0) {
      rx_len_ += static_cast<size_t>(n);
      while (!stop_threads_.load(std::memory_order_relaxed) && rx_len_ < kRxBufCap) {
        const int more = transport_->read_nonblocking(rx_buf_.data() + rx_len_, kRxBufCap - rx_len_);
        if (more <= 0) break;
        rx_len_ += static_cast<size_t>(more);
      }
      process_rx_buffer();
    }
  }
}

void UnitreeMotorControl::process_rx_buffer() noexcept {
  constexpr size_t kPktSize = UnitreeProtocol::kRxPacketSize;
  size_t offset = 0;

  while (rx_len_ - offset >= kPktSize) {
    bool found = false;
    size_t hdr_pos = offset;
    for (size_t i = offset; i + 1 < rx_len_; ++i) {
      if (rx_buf_[i] == 0xFC && rx_buf_[i + 1] == 0xEE) {
        hdr_pos = i;
        found = true;
        break;
      }
    }

    if (!found) {
      if (rx_len_ > 0 && rx_buf_[rx_len_ - 1] == 0xFC) {
        rx_buf_[0] = 0xFC;
        rx_len_ = 1;
      } else {
        rx_len_ = 0;
      }
      return;
    }

    if (rx_len_ - hdr_pos < kPktSize) {
      offset = hdr_pos;
      break;
    }

    UnitreeFeedback fb{};
    if (UnitreeProtocol::parse_feedback_packet(&rx_buf_[hdr_pos], kPktSize, fb)) {
      if (fb.error_code != 0u) {
        rx_errors_.fetch_add(1, std::memory_order_relaxed);
      }
      Motor* m = find_motor(fb.motor_id);
      if (m != nullptr) {
        m->receive_data(fb.position, fb.speed, fb.torque);
      } else {
        unknown_id_.fetch_add(1, std::memory_order_relaxed);
      }
      offset = hdr_pos + kPktSize;
    } else {
      rx_crc_errors_.fetch_add(1, std::memory_order_relaxed);
      offset = hdr_pos + 2;
    }
  }

  if (offset > 0) {
    const size_t rem = rx_len_ - offset;
    if (rem > 0) {
      std::memmove(rx_buf_.data(), rx_buf_.data() + offset, rem);
    }
    rx_len_ = rem;
  }
}

}  // namespace motor
