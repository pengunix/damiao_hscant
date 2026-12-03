/**
 * @file rs485_loopback.hpp
 * @brief 双串口 RS485 硬件回环延迟测量核心引擎（支持单向 A->B 与半双工乒乓 A->B->A 测量）。
 */
#ifndef RS485_LOOPBACK_HPP
#define RS485_LOOPBACK_HPP

#include "unitree_motor.hpp"
#include "rt_utils.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <cstdint>
#include <cstring>
#include <ctime>
#include <thread>
#include <vector>

namespace rs485_test {

struct LoopbackPacket {
  static constexpr size_t kReqSize = 20;   // Matches IM6014 TX packet size
  static constexpr size_t kRspSize = 26;   // Matches IM6014 RX packet size
  static constexpr uint8_t kReqMagic0 = 0xAA;
  static constexpr uint8_t kReqMagic1 = 0x55;
  static constexpr uint8_t kRspMagic0 = 0x55;
  static constexpr uint8_t kRspMagic1 = 0xAA;

  static void encode_request(uint32_t seq, uint64_t tx_ts_ns,
                             std::array<uint8_t, kReqSize>& out) noexcept {
    out.fill(0);
    out[0] = kReqMagic0;
    out[1] = kReqMagic1;
    out[2] = 0xDE;
    out[3] = 0xAD;
    std::memcpy(&out[4], &seq, sizeof(seq));
    std::memcpy(&out[8], &tx_ts_ns, sizeof(tx_ts_ns));
    const uint32_t crc = motor::IM6014Protocol::calculate_crc32(out.data(), 16);
    std::memcpy(&out[16], &crc, sizeof(crc));
  }

  static bool decode_request(const uint8_t* data, size_t len,
                             uint32_t& seq_out, uint64_t& tx_ts_ns_out) noexcept {
    if (data == nullptr || len < kReqSize) return false;
    if (data[0] != kReqMagic0 || data[1] != kReqMagic1 ||
        data[2] != 0xDE || data[3] != 0xAD) {
      return false;
    }
    uint32_t crc_rx = 0;
    std::memcpy(&crc_rx, &data[16], sizeof(crc_rx));
    if (crc_rx != motor::IM6014Protocol::calculate_crc32(data, 16)) {
      return false;
    }
    std::memcpy(&seq_out, &data[4], sizeof(seq_out));
    std::memcpy(&tx_ts_ns_out, &data[8], sizeof(tx_ts_ns_out));
    return true;
  }

  static void encode_response(uint32_t seq, uint64_t rx_ts_ns,
                              std::array<uint8_t, kRspSize>& out) noexcept {
    out.fill(0);
    out[0] = kRspMagic0;
    out[1] = kRspMagic1;
    out[2] = 0xBE;
    out[3] = 0xEF;
    std::memcpy(&out[4], &seq, sizeof(seq));
    std::memcpy(&out[8], &rx_ts_ns, sizeof(rx_ts_ns));
    // Same 4-byte-aligned CRC32 over bytes 2..21 (20 bytes) as IM6014 RX
    const uint32_t crc = motor::IM6014Protocol::calculate_crc32(&out[2], 20);
    std::memcpy(&out[22], &crc, sizeof(crc));
  }

  static bool decode_response(const uint8_t* data, size_t len,
                              uint32_t& seq_out, uint64_t& rx_ts_ns_out) noexcept {
    if (data == nullptr || len < kRspSize) return false;
    if (data[0] != kRspMagic0 || data[1] != kRspMagic1 ||
        data[2] != 0xBE || data[3] != 0xEF) {
      return false;
    }
    uint32_t crc_rx = 0;
    std::memcpy(&crc_rx, &data[22], sizeof(crc_rx));
    if (crc_rx != motor::IM6014Protocol::calculate_crc32(&data[2], 20)) {
      return false;
    }
    std::memcpy(&seq_out, &data[4], sizeof(seq_out));
    std::memcpy(&rx_ts_ns_out, &data[8], sizeof(rx_ts_ns_out));
    return true;
  }
};

struct LatencyStats {
  size_t valid_count{0};
  double min_us{0.0};
  double mean_us{0.0};
  double p95_us{0.0};
  double p99_us{0.0};
  double max_us{0.0};
};

struct DualPortLoopbackResult {
  int iterations{0};
  int timeouts{0};
  int crc_errors{0};
  int seq_mismatches{0};
  bool ping_pong{true};
  LatencyStats one_way{};
  LatencyStats round_trip{};
};

inline LatencyStats compute_stats(std::vector<double>& samples) {
  LatencyStats s{};
  if (samples.empty()) return s;
  std::sort(samples.begin(), samples.end());
  double sum = 0.0;
  for (double v : samples) sum += v;
  const size_t n = samples.size();
  s.valid_count = n;
  s.min_us = samples.front();
  s.mean_us = sum / static_cast<double>(n);
  s.p95_us = samples[std::min(n - 1, static_cast<size_t>(0.95 * (n - 1)))];
  s.p99_us = samples[std::min(n - 1, static_cast<size_t>(0.99 * (n - 1)))];
  s.max_us = samples.back();
  return s;
}

inline int64_t monotonic_now_ns() noexcept {
  struct timespec ts {};
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return static_cast<int64_t>(ts.tv_sec) * 1000000000LL + static_cast<int64_t>(ts.tv_nsec);
}

inline DualPortLoopbackResult run_dual_port_loopback(
    motor::ISerialTransport& port_a,
    motor::ISerialTransport& port_b,
    int iterations,
    bool ping_pong = true,
    int64_t turnaround_ns = 0,
    int timeout_ms = 20,
    int64_t inter_probe_ns = 1000000,
    int rt_priority = 80,
    int cpu_a = -1,
    int cpu_b = -1) {
  DualPortLoopbackResult res{};
  res.iterations = iterations;
  res.ping_pong = ping_pong;

  std::vector<double> one_way_samples;
  std::vector<double> rtt_samples;
  one_way_samples.reserve(iterations);
  rtt_samples.reserve(iterations);

  std::atomic<bool> stop_b{false};
  std::atomic<bool> b_ready{false};
  std::atomic<int> b_crc_errors{0};

  // Port B thread: receives special request from Port A, records exact RX timestamp,
  // and (if ping_pong) sends special response back to Port A.
  std::atomic<uint32_t> last_oneway_seq{UINT32_MAX};
  std::atomic<int64_t> last_oneway_rx_ns{0};

  std::thread b_thread([&]() {
    motor_rt::configure_thread_rt({"rs485_lb_b", SCHED_FIFO, rt_priority, cpu_b});
    std::array<uint8_t, 512> buf{};
    size_t len = 0;

    // Drain any stale bytes on B
    while (port_b.read_nonblocking(buf.data(), buf.size()) > 0) {
    }
    b_ready.store(true, std::memory_order_release);

    while (!stop_b.load(std::memory_order_acquire)) {
      if (len >= buf.size()) len = 0;
      const int n = port_b.wait_and_read(buf.data() + len, buf.size() - len, 2);
      if (n <= 0) continue;
      const int64_t t_rx = monotonic_now_ns();
      len += static_cast<size_t>(n);

      while (port_b.read_nonblocking(buf.data() + len, buf.size() - len) > 0) {
        // Note: already timestamped arrival; keep len updated
      }

      size_t off = 0;
      while (len - off >= LoopbackPacket::kReqSize) {
        bool found = false;
        size_t hdr = off;
        for (size_t i = off; i + 1 < len; ++i) {
          if (buf[i] == LoopbackPacket::kReqMagic0 && buf[i + 1] == LoopbackPacket::kReqMagic1) {
            hdr = i;
            found = true;
            break;
          }
        }
        if (!found) {
          if (len > 0 && buf[len - 1] == LoopbackPacket::kReqMagic0) {
            buf[0] = LoopbackPacket::kReqMagic0;
            len = 1;
          } else {
            len = 0;
          }
          off = 0;
          break;
        }
        if (len - hdr < LoopbackPacket::kReqSize) {
          off = hdr;
          break;
        }

        uint32_t seq = 0;
        uint64_t tx_ts = 0;
        if (LoopbackPacket::decode_request(&buf[hdr], LoopbackPacket::kReqSize, seq, tx_ts)) {
          last_oneway_rx_ns.store(t_rx, std::memory_order_relaxed);
          last_oneway_seq.store(seq, std::memory_order_release);

          if (ping_pong) {
            if (turnaround_ns > 0) {
              motor_rt::sleep_relative_ns(turnaround_ns);
            }
            std::array<uint8_t, LoopbackPacket::kRspSize> rsp{};
            LoopbackPacket::encode_response(seq, static_cast<uint64_t>(t_rx), rsp);
            port_b.write_all(rsp.data(), rsp.size());
          }
          off = hdr + LoopbackPacket::kReqSize;
        } else {
          b_crc_errors.fetch_add(1, std::memory_order_relaxed);
          off = hdr + 2;
        }
      }
      if (off > 0) {
        const size_t rem = len - off;
        if (rem > 0) std::memmove(buf.data(), buf.data() + off, rem);
        len = rem;
      }
    }
  });

  motor_rt::configure_thread_rt({"rs485_lb_a", SCHED_FIFO, rt_priority, cpu_a});
  while (!b_ready.load(std::memory_order_acquire)) {
    motor_rt::sleep_relative_ns(100000);
  }

  std::array<uint8_t, 512> a_buf{};
  while (port_a.read_nonblocking(a_buf.data(), a_buf.size()) > 0) {
  }

  for (int iter = 0; iter < iterations; ++iter) {
    const uint32_t seq = static_cast<uint32_t>(iter);
    std::array<uint8_t, LoopbackPacket::kReqSize> req{};

    const int64_t t_tx = monotonic_now_ns();
    LoopbackPacket::encode_request(seq, static_cast<uint64_t>(t_tx), req);

    if (!port_a.write_all(req.data(), req.size())) {
      ++res.timeouts;
      continue;
    }

    if (!ping_pong) {
      // Wait for Port B to receive seq
      const int64_t deadline = t_tx + static_cast<int64_t>(timeout_ms) * 1000000LL;
      bool ok = false;
      while (monotonic_now_ns() < deadline) {
        if (last_oneway_seq.load(std::memory_order_acquire) == seq) {
          const int64_t rx_ns = last_oneway_rx_ns.load(std::memory_order_relaxed);
          one_way_samples.push_back(static_cast<double>(rx_ns - t_tx) / 1000.0);
          ok = true;
          break;
        }
        motor_rt::sleep_relative_ns(20000);
      }
      if (!ok) ++res.timeouts;
    } else {
      // Wait for Port A to receive 26-byte pong response from Port B
      size_t a_len = 0;
      bool ok = false;
      const int64_t deadline = t_tx + static_cast<int64_t>(timeout_ms) * 1000000LL;
      while (monotonic_now_ns() < deadline) {
        const int n = port_a.wait_and_read(a_buf.data() + a_len, a_buf.size() - a_len, 2);
        if (n <= 0) continue;
        const int64_t t_pong = monotonic_now_ns();
        a_len += static_cast<size_t>(n);

        for (size_t i = 0; i + LoopbackPacket::kRspSize <= a_len; ++i) {
          if (a_buf[i] == LoopbackPacket::kRspMagic0 &&
              a_buf[i + 1] == LoopbackPacket::kRspMagic1) {
            uint32_t rsp_seq = 0;
            uint64_t b_rx_ns = 0;
            if (LoopbackPacket::decode_response(&a_buf[i], LoopbackPacket::kRspSize, rsp_seq, b_rx_ns)) {
              if (rsp_seq == seq) {
                one_way_samples.push_back(
                    static_cast<double>(static_cast<int64_t>(b_rx_ns) - t_tx) / 1000.0);
                rtt_samples.push_back(static_cast<double>(t_pong - t_tx) / 1000.0);
                ok = true;
                break;
              } else {
                ++res.seq_mismatches;
              }
            } else {
              ++res.crc_errors;
            }
          }
        }
        if (ok) break;
      }
      if (!ok) ++res.timeouts;
    }

    if (inter_probe_ns > 0) {
      motor_rt::sleep_relative_ns(inter_probe_ns);
    }
  }

  stop_b.store(true, std::memory_order_release);
  b_thread.join();

  res.crc_errors += b_crc_errors.load(std::memory_order_relaxed);
  res.one_way = compute_stats(one_way_samples);
  res.round_trip = compute_stats(rtt_samples);
  return res;
}

}  // namespace rs485_test

#endif  // RS485_LOOPBACK_HPP
