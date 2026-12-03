#include "rs485_loopback.hpp"

#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <string>

namespace {

int read_ftdi_latency_timer_ms(const std::string& dev_path) {
  const auto slash = dev_path.find_last_of('/');
  const std::string dev_name = (slash == std::string::npos) ? dev_path : dev_path.substr(slash + 1);
  const std::string sysfs1 = "/sys/bus/usb-serial/devices/" + dev_name + "/latency_timer";
  std::ifstream ifs(sysfs1);
  if (!ifs.is_open()) {
    const std::string sysfs2 = "/sys/class/tty/" + dev_name + "/device/latency_timer";
    ifs.open(sysfs2);
  }
  int val = -1;
  if (ifs.is_open()) {
    ifs >> val;
  }
  return val;
}

void print_usage(const char* argv0) {
  std::printf(
      "Usage: %s <port_a> <port_b> [baudrate=6000000] [iterations=200] [mode=pingpong|oneway] [turnaround_us=0]\n"
      "  Connect port_a and port_b RS485 buses together (A<->A, B<->B).\n"
      "  Sends CRC32-verified special packets from port_a to port_b (20B req, 26B rsp)\n"
      "  and measures both one-way (A->B) and round-trip (A->B->A) latency.\n",
      argv0);
}

}  // namespace

int main(int argc, char** argv) {
  if (argc < 3) {
    print_usage(argv[0]);
    return 1;
  }

  const std::string port_a_path = argv[1];
  const std::string port_b_path = argv[2];
  const int baudrate = (argc >= 4) ? std::atoi(argv[3]) : 6000000;
  const int iterations = (argc >= 5) ? std::atoi(argv[4]) : 200;
  const std::string mode = (argc >= 6) ? argv[5] : "pingpong";
  const bool ping_pong = (mode != "oneway");
  const int64_t turnaround_ns = (argc >= 7) ? static_cast<int64_t>(std::atoi(argv[6])) * 1000LL : 0;

  motor_rt::configure_process_rt_memory();

  motor::LinuxSerialTransport port_a;
  motor::LinuxSerialTransport port_b;
  if (!port_a.open(port_a_path.c_str(), baudrate)) {
    std::fprintf(stderr, "Failed to open port_a %s at %d bps\n", port_a_path.c_str(), baudrate);
    return 1;
  }
  if (!port_b.open(port_b_path.c_str(), baudrate)) {
    std::fprintf(stderr, "Failed to open port_b %s at %d bps\n", port_b_path.c_str(), baudrate);
    return 1;
  }

  const int lat_a = read_ftdi_latency_timer_ms(port_a_path);
  const int lat_b = read_ftdi_latency_timer_ms(port_b_path);
  if (lat_a > 1 || lat_b > 1) {
    std::printf(
        "[WARN] FTDI latency_timer is >1 ms (port_a=%d ms, port_b=%d ms). "
        "Run scripts/setup_serial.sh to set 1 ms!\n",
        lat_a, lat_b);
  }

  const int ncpu = motor_rt::get_online_cpu_count();
  const int cpu_a = (ncpu >= 8) ? 4 : -1;
  const int cpu_b = (ncpu >= 8) ? 5 : -1;

  std::printf(
      "RS485 Dual-Port Loopback Test: %s <-> %s @ %d bps | mode=%s | iters=%d | "
      "ASYNC_LOW_LATENCY(A=%s, B=%s) | FTDI latency_timer(A=%dms, B=%dms)\n",
      port_a_path.c_str(), port_b_path.c_str(), baudrate,
      ping_pong ? "pingpong" : "oneway", iterations,
      port_a.low_latency_enabled() ? "ON" : "off",
      port_b.low_latency_enabled() ? "ON" : "off",
      lat_a, lat_b);

  const auto res = rs485_test::run_dual_port_loopback(
      port_a, port_b, iterations, ping_pong, turnaround_ns, 20, 1000000, 80, cpu_a, cpu_b);

  std::printf(
      "\n=== RS485 Dual-Port Loopback Report (%s <-> %s) ===\n"
      "  Valid / Total  : %zu / %d (timeouts=%d, crc_err=%d, seq_mismatch=%d)\n"
      "  One-Way (A->B) : min=%.1f us, mean=%.1f us, p95=%.1f us, p99=%.1f us, max=%.1f us\n",
      port_a_path.c_str(), port_b_path.c_str(),
      res.one_way.valid_count, res.iterations, res.timeouts, res.crc_errors, res.seq_mismatches,
      res.one_way.min_us, res.one_way.mean_us, res.one_way.p95_us,
      res.one_way.p99_us, res.one_way.max_us);

  if (ping_pong) {
    std::printf(
        "  Ping-Pong RTT  : min=%.1f us, mean=%.1f us, p95=%.1f us, p99=%.1f us, max=%.1f us\n",
        res.round_trip.min_us, res.round_trip.mean_us, res.round_trip.p95_us,
        res.round_trip.p99_us, res.round_trip.max_us);
  }
  std::printf("=========================================================\n");

  return (res.one_way.valid_count == 0) ? 2 : 0;
}
