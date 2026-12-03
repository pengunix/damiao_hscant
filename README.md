# motor_ros

ROS 2 实时多总线电机控制节点，支持通过 **SocketCAN**（达妙 `DM*`、灵足 `RS*`）与 **Linux RS485 串口**（宇树 / `IM6014`）控制多腿足机器人关节驱动，支持 `SCHED_FIFO` 实时调度、热路径零动态内存分配以及 YAML 可调控制频率（最高 5000 Hz 架构设计）。

## 目录

- [概述](#概述)
- [支持的电机](#支持的电机)
- [项目结构](#项目结构)
- [依赖](#依赖)
- [编译与测试](#编译与测试)
- [配置](#配置)
- [运行与延迟优化](#运行与延迟优化)
- [生成 Doxygen 中文 API 文档](#生成-doxygen-中文-api-文档)
- [ROS 2 接口](#ros-2-接口)
- [控制模式](#控制模式)

---

## 概述

`motor_ros` 是一个面向 Linux `PREEMPT_RT` 内核优化的 ROS 2 (`ament_cmake`) 软件包，核心特性包括：

- **硬实时调度与零动态分配**：主控制循环运行在 `SCHED_FIFO`（优先级 80）与 `clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME)` 绝对定时器上，配合 `mlockall(MCL_CURRENT | MCL_FUTURE)`、64 KiB 栈预触碰以及大小核（big.LITTLE）亲和性隔离；热路径使用无锁三缓冲（`LockFreeTripleBuffer`）、无锁环形队列（`FixedRingBuffer`）与 `SeqLock` 状态读取，实现零 `malloc`/`new`。
- **三类电机协议模块化分离**：
  - `dm_motor.hpp/.cpp`：达妙（`DM*`）与灵足 DM 兼容模式（`RS*`）共用 CAN-MIT 协议；
  - `rs_motor.hpp/.cpp`：灵足（`RS*`）私有扩展 CAN 协议占位（预留扩展）；
  - `unitree_motor.hpp/.cpp`：宇树 / `IM6014` RS485 串口协议（6 Mbps `termios2`、`ASYNC_LOW_LATENCY`、CRC32 校验）。
- **混合总线与可调控制频率**：支持纯 CAN、纯 RS485（`/dev/ttyUSB0`~`3`）以及单腿内 CAN+RS485 混用，可通过 YAML `global.control_rate` 调整主循环频率。

## 支持的电机

### 1. DM 系列与 RS 系列（CAN-MIT 协议，`dm_motor`）

| 型号 | 峰值转矩 (N·m) | 备注 |
|------|:-------------:|------|
| DM4310 / DM4310_48V | 10 | 标准 / 48V |
| DM4340 / DM4340_48V | 28 | 标准 / 48V |
| DM6006 | 12 | |
| DM8006 | 20 | |
| DM8009 | 54 | |
| DM10010L / DM10010 | 200 | 大扭矩 |
| DMH3510 / DMH6215 / DMG6220 | 1 / 10 / 10 | |
| RS00 / RS01 / RS02 / RS03 / RS04 / RS05 / RS06 | 14 / 17 / 17 / 60 / 120 / 5.5 / 36 | DM 兼容模式 |

### 2. RS 自有私有协议（`rs_motor`，待实现占位）

- 可在 YAML 中通过 `protocol: rs_native` 显式指定，当前初始化阶段会报错提示尚未实现。

### 3. 宇树 / IM6014 RS485 串口电机（`unitree_motor`）

| YAML `motor_type` 别名 | 协议波特率 | 减速比 | 说明 |
|------|:---------:|:------:|------|
| `IM6014` / `UNITREE` / `GO_M8010` | 6000000 bps | `38.0 / 3.0` | 20 B 下行 (`0xFE 0xEE`) / 26 B 上行 (`0xFC 0xEE`) + CRC32 |

## 项目结构

```text
damiao_hscant/
├── CMakeLists.txt                  # CMake 构建与 CTest / Doxygen 配置
├── Doxyfile                        # Doxygen 中文 API 文档配置
├── package.xml                     # ROS 2 包描述
├── README.md                       # 中文使用文档（本文件）
├── REALTIME.md                     # 实时分析与优化报告（英文）
├── REALTIME_zh.md                  # 实时分析与优化报告（中文）
├── conf/
│   ├── motors.yaml                 # 默认四腿 CAN 配置
│   ├── damiao_wheel.yaml           # 达妙轮腿配置
│   ├── damiao_foot.yaml            # 达妙足式配置
│   ├── rs_wheel.yaml               # RS 轮腿配置
│   ├── im6014.yaml                 # 四腿 RS485 (/dev/ttyUSB0~3) 配置
│   └── mixed_can_rs485.yaml        # 500Hz 单腿 CAN+RS485 混合配置示例
├── include/
│   ├── rt_utils.hpp                # SCHED_FIFO、mlockall、无锁三缓冲、抖动统计
│   ├── motor_base.hpp              # Motor (SeqLock)、FixedRingBuffer、IMotorBus 接口
│   ├── dm_motor.hpp                # DM*/RS* CAN-MIT 驱动与 SocketCAN 零分配传输
│   ├── rs_motor.hpp                # RS* 自有协议占位头文件
│   ├── unitree_motor.hpp           # Unitree/IM6014 RS485 协议、termios2 与总线控制器
│   └── motor_control_system.hpp    # 实时控制调度与 YAML/ROS2 系统集成
├── src/
│   ├── motor_base.cpp              # 电机基类与 limit_param 表
│   ├── dm_motor.cpp                # CAN-MIT 驱动实现
│   ├── rs_motor.cpp                # RS* 自有协议空实现占位
│   ├── unitree_motor.cpp           # RS485 编解码、Linux 串口传输与控制实现
│   ├── motor_control_system.cpp    # 混合总线路由与 SCHED_FIFO 主循环
│   └── motor_node.cpp              # ROS 2 节点入口
├── test/
│   ├── test_realtime_jitter.cpp    # CTest：零动态分配、抖动基准、混合总线与回环测试
│   ├── serial_latency_test.cpp     # 单串口实机/短接往返延迟测试工具
│   ├── rs485_loopback.hpp          # 双串口 RS485 回环测试核心引擎
│   └── rs485_loopback_test.cpp     # 双串口 RS485 单向/乒乓延迟测试工具
├── launch/
│   ├── motor_node.launch.py        # 通用启动文件（支持 config_file 参数）
│   └── setup_node.launch.py        # CAN 初始化脚本启动文件
├── scripts/
│   ├── setup_can.sh                # CAN 接口初始化脚本
│   └── setup_serial.sh             # FTDI USB-RS485 latency_timer=1ms 设置脚本
└── lib/
    └── libsockcanpp/               # SocketCAN 封装库（保持上游子模块干净）
```

## 依赖

| 依赖 | 版本要求 | 用途 |
|------|:-------:|------|
| ROS 2 (`rclcpp`, `std_msgs`) | Humble / Jazzy / Lyrical | ROS 2 通信框架 |
| CMake | >= 3.23 | 构建系统 |
| `yaml-cpp` | - | YAML 配置文件解析 |
| `ament_cmake_gtest` | - | CTest 单元测试（`test_realtime_jitter`） |
| `doxygen` + `graphviz` | 可选 | 生成中文 HTML API 文档 |
| C++ Standard | 17 | 语言标准 |

## 编译与测试

```shell
source /opt/ros/lyrical/setup.bash
cd ~/ws
colcon build --packages-select motor_ros --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash

# 运行全部 CTest 实时性、零分配与回环测试
ctest --test-dir ~/ws/build/motor_ros --output-on-failure -V
```

## 配置

所有全局参数、电机定义和腿部总线映射均通过 YAML 文件配置（详见 `conf/motors.yaml`、`conf/im6014.yaml`、`conf/mixed_can_rs485.yaml`）：

```yaml
global:
  control_rate: 500                 # 可调控制频率 (Hz)，默认 200.0
  zero_position: 1.5707963267948    # 零点偏置 (rad)
  calf_gear_ratio: 1.5              # 小腿减速比
  baudrate: 6000000                 # RS485 默认波特率
  tx_pacing_us: 300                 # RS485 半双工发送帧间隔 (us)
  can_tx_pacing_us: 200             # CAN 发送帧间隔 (us)

motors:
  FL_M0: { motor_type: DM8006, slave_id: 0x01, master_id: 0x11 }
  FL_M3: { motor_type: IM6014, slave_id: 0 }

legs:
  FL:
    name: "Front Left"
    can_port: "can0"
    serial_port: "/dev/ttyUSB0"
    motors: [FL_M0, FL_M3]
    directions: [1, -1]
```

## 运行与延迟优化

### 1. 初始化 CAN 与 FTDI RS485 低延迟

```shell
# CAN 接口初始化
ros2 launch motor_ros setup_node.launch.py

# FTDI USB-RS485 适配器设置 latency_timer = 1ms
bash ~/ws/src/damiao_hscant/scripts/setup_serial.sh
```

### 2. 启动主控制节点

```shell
# 默认 CAN 配置
ros2 launch motor_ros motor_node.launch.py

# 使用 IM6014 RS485 配置
ros2 launch motor_ros motor_node.launch.py config_file:=$(ros2 pkg prefix motor_ros)/share/motor_ros/conf/im6014.yaml
```

### 3. 串口与双口 RS485 延迟实测工具

```shell
# 单串口连接实机电机或短接 TX/RX 测量 RTT
ros2 run motor_ros serial_latency_test /dev/ttyUSB0 6000000 0 200 motor

# 双 USB-RS485 口对接 (A+<->A+, B-<->B-) 测量单向与乒乓 RTT
ros2 run motor_ros rs485_loopback_test /dev/ttyUSB0 /dev/ttyUSB1 6000000 200 pingpong 0
```

## 生成 Doxygen 中文 API 文档

安装 `doxygen` 与 `graphviz` 后，在包目录下执行：

```shell
cd ~/ws/src/damiao_hscant
doxygen Doxyfile
# 或通过 CMake 目标生成：
cmake --build ~/ws/build/motor_ros --target doc
```

生成的中文网页文档位于 `docs/html/index.html`。

## ROS 2 接口

### 订阅 Topic：`/dm_cmd` (`motor_ros/msg/Command`)

```text
string[] joint_names    # 关节名称
float64[] pos           # 目标位置 (rad)
float64[] vel           # 目标速度 (rad/s)
float64[] kp            # 位置增益
float64[] kd            # 速度增益
float64[] tau           # 前馈力矩 (N·m)
```

### 发布 Topic：`/dm_states` (`motor_ros/msg/State`)

```text
string[] joint_names    # 关节名称
float64[] pos           # 当前位置 (rad)
float64[] vel           # 当前速度 (rad/s)
float64[] tau           # 当前力矩 (N·m)
```

## 控制模式

- **CAN (`DmMotorControl`)**：默认使用 MIT 力位混合控制（`control_mit`），并保留 `control_pos_vel()` 与 `control_vel()` 接口。
- **RS485 (`UnitreeMotorControl`)**：将 `(kp, kd, q, dq, tau)` 映射为 20 字节 FOC 混合控制帧下发并校验 26 字节反馈。

各电机限幅参数定义在 `src/motor_base.cpp` 的 `limit_param` 数组中。
