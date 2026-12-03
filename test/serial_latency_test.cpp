#include "unitree_motor.hpp"
#include "rt_utils.hpp"

#include <algorithm>
#include <array>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

namespace {

void print_usage(const char* argv0) {
  std::printf(
      "Usage: %s <serial_port> [baudrate=6000000] [motor_id=0] [iterations=200] [mode=motor|loopback]\n"
      "  motor    : Sends 20-byte IM6014 zero-torque poll and times 26-byte 0xFC 0xEE reply RTT.\n"
      "  loopback : Sends 20-byte frame and times exact 20-byte echo RTT (TX/RX shorted).\n",
      argv0);
}

}  // namespace

int main(int argc, char** argv) {
  if (argc < 2) {
    print_usage(argv[0]);
    return 1;
  }

  const std::string port = argv[1];
  const int baudrate = (argc >= 3) ? std::atoi(argv[2]) : 6000000;
  const uint8_t motor_id = static_cast<uint8_t>((argc >= 4) ? std::atoi(argv[3]) : 0);
  const int iterations = (argc >= 5) ? std::atoi(argv[4]) : 200;
  const std::string mode = (argc >= 6) ? argv[5] : "motor";
  const bool loopback = (mode == "loopback");

  motor_rt::configure_process_rt_memory();
  const int ncpu = motor_rt::get_online_cpu_count();
  const int rt_cpu = (ncpu >= 8) ? 4 : -1;
  const auto rt_res = motor_rt::configure_thread_rt({"serial_rtt", SCHED_FIFO, 80, rt_cpu});

  motor::LinuxSerialTransport serial;
  if (!serial.open(port.c_str(), baudrate)) {
    std::fprintf(stderr, "Failed to open %s at %d bps\n", port.c_str(), baudrate);
    return 1;
  }

  std::printf(
      "Serial Latency Test: port=%s baud=%d mode=%s iters=%d "
      "ASYNC_LOW_LATENCY=%s sched=%s(prio=%d)\n",
      port.c_str(), baudrate, loopback ? "loopback" : "motor", iterations,
      serial.low_latency_enabled() ? "ON" : "unsupported/off",
      rt_res.active_policy == SCHED_FIFO ? "SCHED_FIFO" : "SCHED_OTHER",
      rt_res.active_priority);

  std::array<uint8_t, motor::IM6014Protocol::kTxPacketSize> tx{};
  motor::IM6014Protocol::build_control_packet(
      motor_id, 1, false, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, tx);

  const size_t expected_len = loopback
                                  ? motor::IM6014Protocol::kTxPacketSize
                                  : motor::IM6014Protocol::kRxPacketSize;

  std::vector<double> rtt_us;
  rtt_us.reserve(iterations);
  int timeouts = 0;
  int crc_errors = 0;

  std::array<uint8_t, 256> rx_buf{};
  for (int iter = 0; iter < iterations; ++iter) {
    // Drain stale bytes before sending
    while (serial.read_nonblocking(rx_buf.data(), rx_buf.size()) > 0) {
    }

    struct timespec t_start {};
    clock_gettime(CLOCK_MONOTONIC, &t_start);

    if (!serial.write_all(tx.data(), tx.size())) {
      std::fprintf(stderr, "write_all failed at iter %d\n", iter);
      continue;
    }

    size_t rx_len = 0;
    bool got_reply = false;
    while (true) {
      struct timespec t_now {};
      clock_gettime(CLOCK_MONOTONIC, &t_now);
      const int64_t elapsed_ns = motor_rt::timespec_diff_ns(t_now, t_start);
      if (elapsed_ns >= 20000000LL) {  // 20 ms per-packet timeout
        ++timeouts;
        break;
      }

      const int n = serial.wait_and_read(rx_buf.data() + rx_len, rx_buf.size() - rx_len, 2);
      if (n > 0) {
        rx_len += static_cast<size_t>(n);
        if (loopback) {
          if (rx_len >= expected_len &&
              std::memcmp(rx_buf.data(), tx.data(), expected_len) == 0) {
            got_reply = true;
            break;
          }
        } else if (rx_len >= expected_len) {
          for (size_t i = 0; i + expected_len <= rx_len; ++i) {
            if (rx_buf[i] == 0xFC && rx_buf[i + 1] == 0xEE) {
              motor::IM6014Feedback fb{};
              if (motor::IM6014Protocol::parse_feedback_packet(&rx_buf[i], expected_len, fb)) {
                got_reply = true;
                break;
              } else {
                ++crc_errors;
              }
            }
          }
          if (got_reply) {
            break;
          }
        }
      }
    }

    if (got_reply) {
      struct timespec t_end {};
      clock_gettime(CLOCK_MONOTONIC, &t_end);
      rtt_us.push_back(static_cast<double>(motor_rt::timespec_diff_ns(t_end, t_start)) / 1000.0);
    }

    motor_rt::sleep_relative_ns(1000000);  // 1 ms pause between probes
  }

  if (rtt_us.empty()) {
    std::printf("No valid replies received (timeouts=%d, crc_errors=%d).\n", timeouts, crc_errors);
    return 2;
  }

  std::sort(rtt_us.begin(), rtt_us.end());
  double sum = 0.0;
  for (double v : rtt_us) sum += v;
  const size_t n = rtt_us.size();
  const double p95 = rtt_us[std::min(n - 1, static_cast<size_t>(0.95 * (n - 1)))];
  const double p99 = rtt_us[std::min(n - 1, static_cast<size_t>(0.99 * (n - 1)))];

  std::printf(
      "\n=== Serial TX->RX Round-Trip Latency ===\n"
      "  Valid / Total : %zu / %d (timeouts=%d, crc_errors=%d)\n"
      "  RTT (us)      : min=%.1f, mean=%.1f, p95=%.1f, p99=%.1f, max=%.1f\n"
      "========================================\n",
      n, iterations, timeouts, crc_errors,
      rtt_us.front(), sum / static_cast<double>(n), p95, p99, rtt_us.back());
  return 0;
}
