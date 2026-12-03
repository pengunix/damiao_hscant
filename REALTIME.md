# Real-Time Analysis, Optimization, and Modular Motor Architecture (`motor_ros`)

Target platform: `Linux luckfox 6.1.141-rt36 #1 SMP PREEMPT_RT` (ARM64, 8 cores: CPUs 0–3 Cortex-A53 @ 2.016 GHz, CPUs 4–7 Cortex-A72 @ 2.208 GHz), ROS 2 Lyrical (`rmw_fastrtps_cpp`).

---

## 1. Initial Real-Time Analysis (Before Optimization)

Inspection of the original `motor_node.cpp`, `motor.cpp`, `motor.h`, and `lib/libsockcanpp` showed that the original ROS 2 node was **not** a real-time program:

1. **No Real-Time Scheduling or Memory Locking**:
   - All threads ran under `SCHED_OTHER` (CFS) without `mlockall(MCL_CURRENT | MCL_FUTURE)`, stack prefaulting, or CPU affinity, and `CMakeLists.txt` did not default `CMAKE_BUILD_TYPE=Release`.
2. **Non-Deterministic Timing & Signal Handling**:
   - The main loop hardcoded `rclcpp::Rate(200)` instead of `clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, ...)`.
   - `sigint_handler` called `LOGI`, `shutdown()`, and `rclcpp::shutdown()` directly inside an async signal handler.
3. **Dynamic Memory Allocation in the Hot Path**:
   - `send_queue` used `std::queue` (`std::deque`) + `std::mutex` + `std::condition_variable`.
   - `CanDriver::readMessageLock()` in `libsockcanpp` allocated `new unique_lock<mutex>{m_lock}` per RX frame and `CanMessage::getFrameData()` created `std::string`s on TX/RX.
   - `updateState()` called `clear()`/`push_back()` and `publishState()` invoked `rclcpp::Publisher::publish()` on the control loop thread.
   - `controlStep()`, `updateState()`, `control_mit()`, and `get_motor_data()` performed `std::map` / `std::unordered_map` lookups, `std::shared_ptr` copies, and `LOG*`/`printf` calls.
4. **Concurrency & Priority Inversion Hazards**:
   - `cmdCallback()` and `controlStep()` shared `std::mutex cmd_mutex_`.
   - `Motor` state fields had an unsynchronized data race between `recv_thread` and the main loop.
   - `Motor_Control::~Motor_Control()` did not join `recv_thread`.

---

## 2. Refactored Architecture & Optimizations

### A. Real-Time Utilities & Common Motor Base (`include/rt_utils.hpp`, `include/motor_base.hpp`, `src/motor_base.cpp`)
- `configure_process_rt_memory()` (`mallopt` + `mlockall(MCL_CURRENT | MCL_FUTURE)`), `prefault_stack()` (64 KiB), `configure_thread_rt()` (`SCHED_FIFO`, CPU affinity, thread naming).
- `LockFreeTripleBuffer<T>` and `JitterRecorder<MaxSamples>` (zero heap allocations, zero mutexes).
- `Motor` (lock-free SeqLock over `std::atomic<float>`), `FixedRingBuffer<T, 256>` (Vyukov lock-free bounded MPMC ring buffer + POSIX `sem_clockwait`), and `IMotorBus` uniform interface.

### B. Separated Motor Drivers (`*_motor.hpp` / `*_motor.cpp`)
1. **DM / RS CAN-MIT Protocol (`include/dm_motor.hpp`, `src/dm_motor.cpp`)**:
   - `ICanTransport`, `SocketCanTransport` (direct `::poll()`/`::read()`/`::write()` on `CanDriver` FD, keeping `lib/libsockcanpp` submodule untouched), and `DmMotorControl` (`Motor_Control` alias) supporting `DM4310`–`DMG6220` and `RS00`–`RS06` in DM-compatible CAN-MIT mode.
   - `SCHED_FIFO` (prio 75, A72 cores 6/5), O(1) `fast_lookup_[2048]`, atomic error counters, configurable `can_tx_pacing_us` (default 200 us).
2. **RS Native Protocol Placeholder (`include/rs_motor.hpp`, `src/rs_motor.cpp`)**:
   - Unimplemented placeholder for Robstride's native extended-CAN protocol (`protocol: rs_native` in YAML cleanly reports unimplemented at initialization).
3. **Unitree / IM6014 RS485 Protocol (`include/unitree_motor.hpp`, `src/unitree_motor.cpp`)**:
   - `UnitreeProtocol` (`IM6014Protocol` alias): 20-byte `0xFE 0xEE` TX / 26-byte `0xFC 0xEE` RX packets, `kRatio = 38.0 / 3.0`, CRC32 validation.
   - `LinuxSerialTransport`: Linux `<asm/termbits.h>` `termios2` (`BOTHER`) supporting 6,000,000 bps on `/dev/ttyUSB0`–`/dev/ttyUSB3` and `ASYNC_LOW_LATENCY` (`TIOCGSERIAL`/`TIOCSSERIAL`).
   - `UnitreeMotorControl` (`IM6014_Control` alias): one serial port per leg, `FixedRingBuffer`, fixed 512 B RX framing buffer, `SCHED_FIFO` TX/RX threads (prio 75, A72 cores 6/5), configurable `tx_pacing_us` (default 300 us).
   - `scripts/setup_serial.sh`: sets FTDI `latency_timer` to `1` ms on `/sys/bus/usb-serial/devices/ttyUSB*/latency_timer`.

### C. Mixed-Bus Control System & FIFO Loop (`include/motor_control_system.hpp`, `src/motor_control_system.cpp`, `src/motor_node.cpp`)
- Per-motor `IMotorBus*` routing in `RuntimeMotorSlot` supports pure CAN, pure RS485 (`conf/im6014.yaml`), and intra-leg mixed CAN + RS485 (`conf/mixed_can_rs485.yaml`), plus all existing `conf/*.yaml` files.
- Adjustable `global.control_rate` in YAML (default `200.0` Hz, range `(0, 5000]`).
- `runRtLoop()` runs under `SCHED_FIFO` (prio 80, Cortex-A72 core 4) using `clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, ...)` with overrun resynchronization; ROS executor and publisher run as `SCHED_OTHER` on Cortex-A53 cores 0–3 via `LockFreeTripleBuffer`.

### D. Test Suite & Diagnostic Tools (`test/`)
All test code lives under `test/`:
- `test/test_realtime_jitter.cpp` (CTest target `test_realtime_jitter` with `-Wl,--wrap=malloc/calloc/realloc/free`)
- `test/serial_latency_test.cpp` (single-port live motor / hardware loopback RTT tool)
- `test/rs485_loopback.hpp` & `test/rs485_loopback_test.cpp` (dual-port RS485 A↔B one-way & ping-pong latency tool)

---

## 3. Verification Results

Built via `colcon build --packages-select motor_ros --cmake-args -DCMAKE_BUILD_TYPE=Release` and tested with `ctest --test-dir ~/ws/build/motor_ros --output-on-failure -V`:

- **11/11 GTest cases passed** (`1/1 Test #1: test_realtime_jitter ............. Passed 13.46 sec`):
  - `ZeroDynamicAllocationInCanControlLoop` / `ZeroDynamicAllocationInRs485ControlLoop` / `MixedCanAndRs485ZeroAllocAnd500HzJitter`: **0** `malloc`/`calloc`/`realloc`/`free` calls in the RT hot loop.
  - `MainLoopJitter200HzCAN` (1,000 iters @ 200 Hz, `SCHED_FIFO` prio 80, `mlockall` OK): `0` overruns, wakeup jitter `mean=0.86 us, p99=4.02 us, max=4.91 us`.
  - `MainLoopJitter200HzRS485` (1,000 iters @ 200 Hz, `SCHED_FIFO` prio 80, `mlockall` OK): `0` overruns, wakeup jitter `mean=0.90 us, p99=5.18 us, max=7.30 us`.
  - `MixedCanAndRs485ZeroAllocAnd500HzJitter` (1,000 iters @ 500 Hz, 8 buses, `SCHED_FIFO` prio 80, `mlockall` OK): `0` overruns, `tx_dropped=0`, wakeup jitter `min=0.43 us, mean=0.70 us, p95=1.61 us, p99=3.80 us, max=5.88 us`, exec time `mean=17.50 us, max=39.88 us`.
  - `DualPortRs485LoopbackLatency`: 100/100 frames valid, 0 timeouts, 0 CRC errors (`oneway_mean=8.83 us, rtt_mean=17.68 us, max=29.67 us`).
  - `LoadAllExampleConfFilesAndControlRate`, `LinuxSerialTransportPtyRoundTripLatency`, `RejectUnimplementedRsNativeProtocol`, `IM6014ProtocolCodecAndCrc`, `FifoSchedulingConfiguration`: all passed.
