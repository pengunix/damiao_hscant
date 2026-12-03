# Real-Time Analysis and Optimization Summary (`motor_ros`)

Target platform: `Linux luckfox 6.1.141-rt36 #1 SMP PREEMPT_RT` (ARM64, 8 cores: CPUs 0–3 Cortex-A53 @ 2.016 GHz, CPUs 4–7 Cortex-A72 @ 2.208 GHz), ROS 2 Lyrical (`rmw_fastrtps_cpp`).

---

## 1. Initial Real-Time Analysis (Before Optimization)

Inspection of `src/motor_node.cpp`, `src/motor.cpp`, `include/motor.h`, and `lib/libsockcanpp` showed that the original ROS 2 node was **not** a real-time program:

1. **No Real-Time Scheduling or Memory Locking**:
   - All threads (200 Hz control loop, ROS executor, CAN TX/RX threads) ran under `SCHED_OTHER` (CFS), allowing preemption by non-RT system/DDS tasks.
   - `mlockall(MCL_CURRENT | MCL_FUTURE)` and stack prefaulting were absent, leaving the hot path exposed to page-fault latency spikes.
   - No CPU affinity was set on the asymmetric big.LITTLE SoC.
   - `CMakeLists.txt` did not default `CMAKE_BUILD_TYPE`, causing unoptimized `-O0` builds when not explicitly passed.
2. **Non-Deterministic Timing & Signal Handling**:
   - The main 200 Hz loop used `rclcpp::Rate(200)` instead of absolute monotonic `clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, ...)`.
   - `sigint_handler` called `LOGI` (`RCLCPP_INFO`), `shutdown()`, and `rclcpp::shutdown()` directly inside an async signal handler (undefined behavior / deadlock risk).
3. **Dynamic Memory Allocation in the Hot Path**:
   - `Motor_Control::send_queue` used `motor::Queue<Can_Send_Frame>` backed by `std::queue` (`std::deque`), which dynamically allocates/frees 512 B blocks during push/pop and holds a `std::mutex` + `std::condition_variable`.
   - `CanDriver::readMessageLock()` in `libsockcanpp` allocated `new unique_lock<mutex>{m_lock}` on the heap on **every received CAN frame**, and `CanMessage::getFrameData()` constructed a `std::string` on every `sendMessage()` and `get_motor_data()` call.
   - `MotorControlSystem::updateState()` called `motor_state_msg_.pos.clear()` and `push_back()` on every tick, and `publishState()` invoked `rclcpp::Publisher::publish()` (CDR serialization, RMW/DDS locks, and dynamic `string[]`/`float64[]` handling) directly on the control loop thread.
   - `MotorControlSystem::controlStep()` and `updateState()` performed repeated `std::map<std::string, ...>` lookups on every iteration, and `Motor_Control::control_mit()` / `get_motor_data()` performed `std::unordered_map` lookups and `std::shared_ptr` copies on every motor/frame.
   - `Motor` contained an unused `std::unordered_map<uint32_t, ValueType> param_map`.
   - `LOGE`/`LOGW`/`printf` calls were placed inside the hot CAN TX/RX paths.
4. **Concurrency & Priority Inversion Hazards**:
   - `cmdCallback()` (non-RT ROS `MultiThreadedExecutor`) and `controlStep()` shared `std::mutex cmd_mutex_`, creating priority-inversion risk.
   - `Motor::state_q`, `state_dq`, `state_tau` had an unsynchronized data race between `recv_thread` (`receive_data`) and the main control loop (`Get_Position`, `Get_Velocity`, `Get_tau`).
   - `Motor_Control::~Motor_Control()` did not join `recv_thread`.

---

## 2. Edits & Optimizations Implemented

### A. Real-Time Utilities (`include/rt_utils.hpp`)
- Added `configure_process_rt_memory()`: configures `mallopt(M_MMAP_MAX, 0)`, `mallopt(M_TRIM_THRESHOLD, -1)`, and `mlockall(MCL_CURRENT | MCL_FUTURE)`.
- Added `prefault_stack()` (64 KiB page-by-page stack touch) and `configure_thread_rt()` (`pthread_setname_np`, `pthread_setaffinity_np`, stack prefault, `pthread_setschedparam(..., SCHED_FIFO, ...)`).
- Added `LockFreeTripleBuffer<T>`: wait-free/lock-free 3-slot triple buffer with zero heap allocations and zero mutexes.
- Added `JitterRecorder<MaxSamples>`: fixed-array latency/jitter and overrun tracker with zero heap allocations.

### B. Zero-Allocation CAN & Motor Layer (`include/motor.h`, `src/motor.cpp`)
- Replaced `Queue<T>` (`std::queue`/`std::mutex`/`std::condition_variable`) with `FixedRingBuffer<Can_Send_Frame, 256>` (lock-free bounded Vyukov atomic ring buffer + POSIX `sem_t` using `sem_clockwait(..., CLOCK_MONOTONIC, ...)`).
- Added `ICanTransport` and `SocketCanTransport` (wrapping the `sockcanpp::CanDriver` socket FD via `::poll()`, `::read()`, and `::write()` on stack `struct can_frame`, bypassing `libsockcanpp`'s `new unique_lock` and `std::string` allocations without modifying the `lib/libsockcanpp` submodule).
- Replaced unsynchronized `Motor` state fields with a lock-free **SeqLock** over `std::atomic<float>` (`receive_data()` / `get_state()`), and removed unused `param_map`.
- Added an O(1) lock-free atomic lookup table `fast_lookup_[2048]` (`std::array<std::atomic<Motor*>, 2048>`) plus fixed `motor_list_[32]` for `control_mit()` and `process_rx_frame()`, eliminating `std::unordered_map` and `std::shared_ptr` refcount churn from the RT loop.
- Replaced hot-path `LOGW`/`LOGE`/`printf` calls with atomic diagnostic counters (`tx_dropped_`, `tx_send_errors_`, `rx_error_frames_`, `unknown_can_id_`).
- Configured `update_thread_` (`can_tx`) and `recv_thread_` (`can_rx`) as `SCHED_FIFO` (priority 75, pinned to Cortex-A72 cores 6 and 5 on 8-core systems), replaced `std::this_thread::sleep_for(800us)` with `clock_nanosleep(CLOCK_MONOTONIC, ...)`, drained all ready RX frames per wakeup, and properly joined `recv_thread_` in `~Motor_Control()`.

### C. Decoupled RT Control System & FIFO Main Loop (`include/motor_control_system.hpp`, `src/motor_control_system.cpp`, `src/motor_node.cpp`)
- Extracted `MotorControlSystem` into `motor_core` static library so both `motor_node` and CTest execute the exact same implementation.
- Pre-flattened `legs_` and `motors_` into contiguous fixed-capacity arrays (`runtime_legs_[kMaxLegs]`, `RuntimeMotorSlot` with precomputed `cmd_zero_offset`, `state_zero_offset`, `gear_ratio`, `inv_gear_ratio`, `flat_index`), eliminating all `std::map` lookups and `std::string` operations from `controlStep()` and `updateState()`.
- Eliminated `cmd_mutex_` and ROS serialization from the RT thread:
  - `/dm_cmd` (`SingleThreadedExecutor` on A53 cores 0–3) writes into `LockFreeTripleBuffer<CommandFrame> cmd_buffer_`.
  - RT `controlStep()` / `updateState()` reads `cmd_buffer_` lock-free and publishes `StateFrame` via `LockFreeTripleBuffer<StateFrame> state_buffer_` + `sem_post(&state_sem_)`.
  - Dedicated non-RT `pub_thread` (A53 cores 0–3) copies into pre-sized `motor_state_msg_` (`resize(total_motors_)` done once at startup) and calls `state_pub->publish(motor_state_msg_)`.
- Replaced `rclcpp::Rate(200)` with `MotorControlSystem::runRtLoop()` using `clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, ...)` under `SCHED_FIFO` (priority 80, pinned to Cortex-A72 core 4 on 8-core systems) with overrun resynchronization.
- Made `sigint_handler` async-signal-safe (only stores `std::atomic<bool> g_stop_requested`).

### D. Build & CTest (`CMakeLists.txt`, `package.xml`, `test/test_realtime_jitter.cpp`)
- Updated `CMakeLists.txt` for ROS 2 Lyrical (`target_link_libraries` with `rclcpp::rclcpp` and `std_msgs::std_msgs`), defaulted `CMAKE_BUILD_TYPE=Release`, added `motor_core` static library, and added `ament_add_gtest(test_realtime_jitter ...)` with `-Wl,--wrap=malloc/calloc/realloc/free`.
- Updated `package.xml` with `<test_depend>ament_cmake_gtest</test_depend>`.
- Added `test/test_realtime_jitter.cpp` with 3 GTest cases:
  1. `ZeroDynamicAllocationInControlLoop`: proves 0 `malloc`/`calloc`/`realloc`/`free` calls across 500 iterations of `controlStep()` + `updateState()` (16 motors, 4 legs).
  2. `FifoSchedulingConfiguration`: verifies `SCHED_FIFO` priority 80 configuration (or clean `EPERM` handling when `RLIMIT_RTPRIO=0`).
  3. `MainLoopJitter200Hz`: runs 1,000 iterations (5 s) at 200 Hz with a concurrent command writer thread and verifies wakeup jitter, execution time, and zero overruns.

---

## 3. Verification Results

Built via `colcon build --packages-select motor_ros --cmake-args -DCMAKE_BUILD_TYPE=Release`.

### Unprivileged `ctest` (`luckfox` user, `ulimit -r 0`, `ulimit -l 8192`)
```
ctest --test-dir ~/ws/build/motor_ros --output-on-failure -V
Policy         : SCHED_OTHER (prio=0, sched_err=1)
mlockall       : FAILED (err=12)
RT CPU         : 4 (online=8)
Iterations     : 1000
Overruns (>5ms): 0
Wakeup Jitter  : min=53.52 us, mean=56.43 us, p95=61.10 us, p99=69.52 us, max=102.99 us
Exec Time      : mean=14.79 us, max=31.70 us
3/3 tests passed (ZeroDynamicAllocationInControlLoop: 0 allocs / 0 frees)
```

### Privileged `SCHED_FIFO` Verification (`sudo .../test_realtime_jitter`)
```
Policy         : SCHED_FIFO (prio=80, sched_err=0)
mlockall       : OK (err=0)
RT CPU         : 4 (online=8)
Iterations     : 1000
Overruns (>5ms): 0
Wakeup Jitter  : min=0.40 us, mean=0.83 us, p95=2.32 us, p99=4.11 us, max=7.11 us
Exec Time      : mean=13.58 us, max=30.11 us
3/3 tests passed (ZeroDynamicAllocationInControlLoop: 0 allocs / 0 frees)
```

---

## 4. Production Deployment Note for `SCHED_FIFO` & `mlockall`

Because the default `luckfox` user environment has `ulimit -r 0` (`RLIMIT_RTPRIO`) and `ulimit -l 8192` (`RLIMIT_MEMLOCK`), `motor_node` logs a warning and falls back to `SCHED_OTHER` unless granted RT privileges via one of:
- Running with `sudo` (or a root systemd service),
- Granting capabilities on the installed binary (`sudo setcap cap_sys_nice,cap_ipc_lock=ep ~/ws/install/motor_ros/lib/motor_ros/motor_node`), or
- Configuring `/etc/security/limits.d/99-realtime.conf` (`luckfox - rtprio 99`, `luckfox - memlock unlimited`).
