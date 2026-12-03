# `motor_ros` 实时性分析、零分配优化与多总线重构说明

目标运行环境：`Linux luckfox 6.1.141-rt36 #1 SMP PREEMPT_RT`（ARM64，8 核：CPU 0–3 为 Cortex-A53 @ 2.016 GHz，CPU 4–7 为 Cortex-A72 @ 2.208 GHz），ROS 2 Lyrical（`rmw_fastrtps_cpp`）。

---

## 1. 优化前的实时性问题分析

改造前对 `motor_node.cpp`、`motor.cpp`、`motor.h` 及底层 `libsockcanpp` 的逐行审计表明，原节点**并非**实时程序，主要存在以下阻塞与不确定性来源：

1. **缺少实时调度与内存锁定**：
   - 主控制循环、ROS 执行器与 CAN 收发线程全部运行在默认 `SCHED_OTHER`（CFS）策略下，随时可能被 DDS 后台线程或系统任务抢占。
   - 未调用 `mlockall(MCL_CURRENT | MCL_FUTURE)` 及线程栈预触碰，运行期存在缺页中断（page fault）毛刺。
   - 未针对异构 big.LITTLE 架构绑定大小核，`CMakeLists.txt` 也未默认设置 `Release`（`-O3`）优化级别。
2. **非确定性定时与异步信号安全隐患**：
   - 主循环采用 `rclcpp::Rate(200)` 相对延时，存在累计漂移，且无法通过配置文件调节控制频率。
   - `sigint_handler` 在异步信号上下文中直接调用 `RCLCPP_INFO`、`shutdown()` 和 `rclcpp::shutdown()`，存在死锁与未定义行为风险。
3. **热路径中的动态堆内存分配**：
   - `Queue<Can_Send_Frame>` 基于 `std::queue`（底层 `std::deque`）+ `std::mutex` + `std::condition_variable`，每次入队/出队都可能触发堆内存块分配与释放。
   - `libsockcanpp` 的 `CanDriver::readMessageLock()` 在**每次接收 CAN 帧**时执行 `new unique_lock<mutex>{m_lock}`，`CanMessage::getFrameData()` 在每次收发时构造 `std::string`。
   - `updateState()` 每周期调用 `clear()` / `push_back()`，并在实时线程中直接调用 `rclcpp::Publisher::publish()`（触发 CDR 序列化、DDS 锁及网络 I/O）。
   - `controlStep()`、`updateState()`、`control_mit()`、`get_motor_data()` 在热路径中高频执行 `std::map` / `std::unordered_map` 查找、`std::shared_ptr` 原子引用计数拷贝以及 `LOG*` / `printf` 输出。
4. **并发竞争与优先级反转**：
   - 非实时 ROS 执行器线程（`cmdCallback`）与主循环（`controlStep`）共用 `std::mutex cmd_mutex_`，存在优先级反转风险。
   - `Motor` 内部状态 `state_q` / `state_dq` / `state_tau` 在接收线程与主控线程之间存在无保护的数据竞争（Data Race）。
   - `Motor_Control::~Motor_Control()` 析构时未 `join()` 接收线程 `recv_thread`。

---

## 2. 模块化结构与实时优化方案

### A. 实时基础设施与电机基类（`include/rt_utils.hpp`、`include/motor_base.hpp`、`src/motor_base.cpp`）
- **内存锁定与线程调度**：`configure_process_rt_memory()` 配置 `mallopt(M_MMAP_MAX, 0)`、`mallopt(M_TRIM_THRESHOLD, -1)` 并调用 `mlockall(MCL_CURRENT | MCL_FUTURE)`；`configure_thread_rt()` 完成 64 KiB 栈预触碰、CPU 绑核与 `SCHED_FIFO` 优先级配置。
- **大小核隔离（8 核 Luckfox）**：
  - 实时主控循环：`SCHED_FIFO` 优先级 `80`，绑定 Cortex-A72 核心 `4`；
  - CAN / RS485 发送线程：`SCHED_FIFO` 优先级 `75`，绑定 Cortex-A72 核心 `6`；
  - CAN / RS485 接收线程：`SCHED_FIFO` 优先级 `75`，绑定 Cortex-A72 核心 `5`；
  - 非实时 ROS 执行器与状态发布线程：`SCHED_OTHER`，限定在 Cortex-A53 核心 `0~3`。
- **无锁数据结构**：
  - `Motor` 采用 **SeqLock**（`std::atomic<uint32_t>` + `std::atomic<float>`），实现零锁、零撕裂的跨线程状态快照读取；
  - `FixedRingBuffer<T, 256>` 采用 Vyukov 有界无锁环形队列 + POSIX `sem_clockwait(CLOCK_MONOTONIC)` 替代 `std::queue` 与 `std::mutex`；
  - `LockFreeTripleBuffer<T>` 实现命令与状态在非实时 ROS 线程和实时主循环之间的等待自由（Wait-Free）无锁传递。

### B. 三类电机驱动分离（`*_motor.hpp` / `*_motor.cpp`）
- **达妙 / 灵足 DM 兼容 CAN-MIT 协议（`include/dm_motor.hpp`、`src/dm_motor.cpp`）**：
   - 统一封装 `ICanTransport` 与 `SocketCanTransport`（直接基于 `CanDriver` 的 `fd` 使用 `poll()`、`read()`、`write()`，保持 `lib/libsockcanpp` 子模块零修改）。
   - `DmMotorControl`（保留 `Motor_Control` 别名）支持 `DM4310`~`DMG6220` 与 `RS00`~`RS06`，使用 O(1) 原子数组 `fast_lookup_[2048]`、原子诊断计数及可配 `can_tx_pacing_us`（默认 `200 us`）。
- **灵足（RS*）自有私有协议占位（`include/rs_motor.hpp`、`src/rs_motor.cpp`）**：
   - 预留独立文件；在 YAML 中显式指定 `protocol: rs_native` 时，初始化阶段会输出未实现提示并安全返回 `false`。
- **宇树 / IM6014 RS485 串口电机（`include/unitree_motor.hpp`、`src/unitree_motor.cpp`）**：
   - `UnitreeProtocol`（保留 `IM6014Protocol` 别名）：实现 20 字节 `0xFE 0xEE` 控制帧与 26 字节 `0xFC 0xEE` 反馈帧编解码及查表法 CRC32 校验（减速比 `38.0 / 3.0`）。
   - `LinuxSerialTransport`：采用 `<asm/termbits.h>` `termios2`（`BOTHER`）支持 `6000000` bps 高波特率，并开启内核 `ASYNC_LOW_LATENCY`（`TIOCGSERIAL`/`TIOCSSERIAL`）。
   - `UnitreeMotorControl`（保留 `IM6014_Control` 别名）：每条腿独立串口（`/dev/ttyUSB0`~`3`），固定 512 B 帧解析缓冲区与 `SCHED_FIFO` 收发线程，支持配置半双工帧间隔 `tx_pacing_us`（默认 `300 us`）。
   - `scripts/setup_serial.sh`：将 FTDI USB 转 RS485 芯片的 `latency_timer` 从默认 `16 ms` 设为 `1 ms`。

### C. 混合总线控制系统与可调控制频率（`include/motor_control_system.hpp`、`src/motor_control_system.cpp`、`src/motor_node.cpp`）
- 每个运行时电机槽位 `RuntimeMotorSlot` 独立持有 `IMotorBus*`，支持纯 CAN、纯 RS485（`conf/im6014.yaml`）以及**单腿内 CAN 与 RS485 混用**（`conf/mixed_can_rs485.yaml`），并完全兼容既有 `conf/*.yaml`。
- 通过 YAML `global.control_rate`（别名 `control_frequency`、`frequency`、`loop_rate`）可自由调节控制频率（`(0, 5000] Hz`，默认 `200 Hz`），主循环基于 `clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, ...)` 定时并具备超时防连发恢复。
- `sigint_handler` 仅原子置位退出标志，确保信号处理异步安全。

### D. 统一归档至 `test/` 的测试套件与工具
- `test/test_realtime_jitter.cpp`：基于 `ament_add_gtest` 与 `-Wl,--wrap=malloc/calloc/realloc/free` 验证零动态分配、`SCHED_FIFO` 调度、主循环抖动及全配置加载。
- `test/serial_latency_test.cpp`：单串口实机电机轮询或 TX/RX 硬件短接延迟测试工具。
- `test/rs485_loopback.hpp` 与 `test/rs485_loopback_test.cpp`：双串口 RS485（A↔A、B↔B）特殊 CRC32 数据包单向（A→B）与乒乓往返（A→B→A）延迟测试工具。

---

## 3. 实测验证结果

编译命令：`colcon build --packages-select motor_ros --cmake-args -DCMAKE_BUILD_TYPE=Release`
测试命令：`ctest --test-dir ~/ws/build/motor_ros --output-on-failure -V`

- **11/11 GTest 用例全部通过**（`1/1 Test #1: test_realtime_jitter ............. Passed 13.46 sec`）：
  - `ZeroDynamicAllocationInCanControlLoop` / `ZeroDynamicAllocationInRs485ControlLoop` / `MixedCanAndRs485ZeroAllocAnd500HzJitter`：实时控制热路径 `malloc/calloc/realloc/free` 调用均为 **0 次**。
  - `MainLoopJitter200HzCAN`（16 电机，1000 次 @ 200 Hz，`SCHED_FIFO` prio 80，`mlockall` 成功）：`0` 次超时，唤醒抖动 `mean=0.86 us, p99=4.02 us, max=4.91 us`。
  - `MainLoopJitter200HzRS485`（16 电机，1000 次 @ 200 Hz，`SCHED_FIFO` prio 80，`mlockall` 成功）：`0` 次超时，唤醒抖动 `mean=0.90 us, p99=5.18 us, max=7.30 us`。
  - `MixedCanAndRs485ZeroAllocAnd500HzJitter`（8 总线 16 电机混用，1000 次 @ 500 Hz，`SCHED_FIFO` prio 80，`mlockall` 成功）：`0` 次超时，`tx_dropped=0`，唤醒抖动 `min=0.43 us, mean=0.70 us, p95=1.61 us, p99=3.80 us, max=5.88 us`，单周期执行耗时 `mean=17.50 us, max=39.88 us`。
  - `DualPortRs485LoopbackLatency`（双口回环 100 次）：`100/100` 成功，`0` 超时，`0` CRC 错误，`oneway_mean=8.83 us, rtt_mean=17.68 us, max=29.67 us`。
