# PiPER Linux Console（松灵 PiPER 全系列 Linux 上位机）

面向 **AgileX 松灵 PiPER 全系列六轴机械臂**（`PiPER` / `PiPER-H` / `PiPER-L` / `PiPER-X` + 原装 `agx_gripper` 平行夹爪）的 Linux 桌面端上位机与安全驱动管理工具，**同时支持单臂与双臂（单窗口集成 / 双窗口独立）**。基于 **PyQt5 + ROS 2 + pyAgxArm** 构建，将界面与 50 Hz 独立控制状态机解耦，支持离线 `--demo` 预览、安全缓慢回零、重力补偿手拖、夹爪标定与实时设备诊断。

![PiPER Linux Console 单臂界面](docs/control_panel_demo.png)

![PiPER Linux Console 末端位姿 IK 解算与控制](docs/control_panel_ik_demo.png)

![PiPER Linux Console 双臂集成界面](docs/control_panel_dual_demo.png)

---

## 主要特性

- **全系列型号自适应**：自动识别 ROS 2 驱动的 `arm_type`，动态切换对应型号的官方关节软限位、URDF 正/逆运动学链、界面滑块刻度、输入校验与重力动力学模型。
- **单臂 & 双臂独立 GUI（共享核心逻辑）**：
  - **单臂 GUI**（`console/piperx_control_panel.py` + `scripts/run_panel.sh`）：纯粹的单臂控制台界面与启动脚本。
  - **双臂 GUI**（`console/piper_dual_panel.py` + `scripts/run_dual_panel.sh`）：独立的双臂控制台程序，顶栏实时展示左臂（`/left_arm`）与右臂（`/right_arm`）状态与使能数，支持全局 **`Esc` 双臂急停保持** 与 **双臂同时回零**，两侧各自独立具备完整的关节控制、实时末端位姿、位姿 IK 解算与负载配置（`.piper_payload_left_arm.json` / `.piper_payload_right_arm.json`），甚至支持左右臂混用不同型号（如左臂 `piper_x` + 右臂 `piper`）。
  - 两者复用同一套底层状态机、运动学求解器、ROS 2 传输层与按 `(can_port, namespace)` 隔离的驱动防冲突锁。
- **独立 50 Hz 安全状态机与统一速度控制**：所有运动指令与看门狗均由独立工作线程执行（而非 GUI 回调），内置通信心跳超时、位置跟随偏差保护、软件限位截断、防重复启动文件锁（`flock` + `/proc` 扫描）与单通道控制门控（`control_enable`）；`piper-start` 自动回零与 `piper-gui` 滑块/微调/IK 前往共享同一套默认速度配置（关节 `15.0 °/s`，范围 `0.2–25.0 °/s`；夹爪 `20.0 mm/s`，范围 `0.2–40.0 mm/s`）。
- **日常操作一站覆盖**：
  - **01 关节控制**：顶部单行「控制设置」横条调节速度与微调步进；六轴关节与夹爪按住拖动、数值输入「按住前往」、微调步进（Jog）；右侧同屏展示「零位」与实时 **「末端位姿（Flange Pose）」** 卡片（同步显示基座系 `X/Y/Z` 米与毫米、`RX/RY/RZ` 弧度与角度，支持一键 **「复制位姿与关节」** 到剪贴板）。
  - **02 位姿 IK**：内置全系列纯 NumPy 6 轴阻尼最小二乘（DLS）逆运动学求解器（`console/piperx_ik.py`），支持一键「填入当前位姿」、点击「IK 解算」预览六轴目标角度/变化量 Δ 与位置/姿态残差（不直接动臂），确认无误后通过 **「按住前往目标位姿」** 六轴平滑同步插补前往，松手立即停止并保持使能。
  - **开机自动安全回零**：`start_driver.sh` 默认在驱动就绪后以统一速度自动安全归零（支持 `--no-home` 跳过），兼容断电停靠在机械限位垫上导致的 J2 / J3 / 夹爪微过零偏移。
  - **03 设备诊断 / 04 模式管理 / 05 操作记录**：逐轴电压、电机/驱动温度、使能状态、故障码与 ROS 2 图拓扑检查；CAN 控制 / Standby 待机切换与安全退出拖动示教；**重力补偿手拖**（支持自定义末端负载质量与法兰质心偏移、六轴阻尼及空爪释放）与夹爪维护。
- **零硬件离线演示**：`--demo` 模式无需 ROS 2 与 CAN 适配器即可直接体验完整界面与交互流程。

---

## 支持型号与官方关节限位

| 型号 (`--arm-type`) | J1 | J2 | J3 | J4 | J5 | J6 | 夹爪 (`agx_gripper`) | 重力补偿 (V188/V189) |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| `piper` (PiPER 标准版) | ±150° | 0°–180° | -170°–0° | ±100° | ±70° | ±170° | 0–100 mm | 支持 |
| `piper_h` (PiPER-H) | ±150° | 0°–180° | -170°–0° | ±135° | ±89.5° | ±170° | 0–100 mm | 支持 |
| `piper_l` (PiPER-L) | ±150° | 0°–180° | -170°–0° | ±127° | ±89.5° | ±170° | 0–100 mm | 支持 |
| `piper_x` (PiPER-X) | ±150° | 0°–180° | -170°–0° | ±89° | ±89° | ±170° | 0–100 mm | 支持 |

---

## 环境要求

- **操作系统**：Ubuntu 24.04（推荐）或其他支持 ROS 2 与 SocketCAN 的 Linux 发行版
- **ROS 2**：ROS 2 Jazzy（其他发行版可通过 `ROS_DISTRO` 环境变量指定）
- **系统依赖**：
  ```bash
  sudo apt update
  sudo apt install -y python3-pyqt5 python3-venv can-utils iproute2 git
  ```
- **固件建议**：模式切换、夹爪标定与重力补偿手拖需松灵 `v188` / `v189` 固件协议。

---

## 快速开始

### 1. 离线体验界面（无需连接机械臂或 ROS 2）

```bash
# 单臂 GUI 离线预览
bash scripts/run_panel.sh --demo                   # 默认预览 PiPER-X
bash scripts/run_panel.sh --demo --arm-type piper  # 预览标准版 PiPER（可换 piper_h / piper_l / piper_x）

# 双臂 GUI 离线预览（独立双臂程序，支持左右臂混用不同型号）
bash scripts/run_dual_panel.sh --demo
bash scripts/run_dual_panel.sh --demo --left-arm-type piper_x --right-arm-type piper
```

### 2. 安装增强版 ROS 2 驱动与 SDK（真机首次运行）

本仓库通过最小化补丁 [patches/agx_arm_ros_piper_console.patch](patches/agx_arm_ros_piper_console.patch) 为上游 `agilexrobotics/agx_arm_ros` 补充了 `SetGravity` 服务、全 PiPER 系列重力补偿模块、控制门控与诊断源时间戳：

```bash
bash scripts/install_driver.sh
```

> 若你本机已有编译好的兼容工作空间，可跳过此步，在运行前设置 `export PIPERX_ROS_SETUP=/path/to/ros2_ws/install/setup.bash`。

### 3. 配置 SocketCAN 并启动真机

#### 单臂启动
```bash
# 1) 启动 CAN 接口（默认 can_piper，波特率 1 Mbps；多卡可用 --serial 指定 USB 序列号）
bash scripts/setup_can.sh can_piper 1000000

# 2) 终端 1：启动 ROS 2 驱动（按实际型号修改 --arm-type）
#    默认在驱动就绪后自动缓慢归零；启动前请确认路径畅通且夹爪为空
bash scripts/start_driver.sh --arm-type piper_x --can-port can_piper
#    若暂不想自动回零，加 --no-home：
#    bash scripts/start_driver.sh --arm-type piper_x --no-home

# 3) 终端 2：启动 Qt 上位机控制台（自动识别驱动的机械臂型号）
bash scripts/run_panel.sh --can-channel can_piper
```

#### 双臂启动（两路独立 CAN + 独立 ROS 命名空间）
```bash
# 1) 按 USB-CAN 序列号分别配置左臂与右臂 CAN 接口
bash scripts/setup_can.sh can_left  1000000 --serial YOUR_LEFT_USB_SERIAL
bash scripts/setup_can.sh can_right 1000000 --serial YOUR_RIGHT_USB_SERIAL

# 2) 终端 1：一键启动双臂 ROS 2 驱动（左臂 /left_arm，右臂 /right_arm）
bash scripts/start_dual_driver.sh --arm-type piper_x --left-can can_left --right-can can_right
#    如果左右臂型号不同，可分别指定：
#    bash scripts/start_dual_driver.sh --left-arm-type piper_x --right-arm-type piper --no-home

# 3) 终端 2：启动独立双臂 GUI 上位机（Esc 一键双臂急停）
bash scripts/run_dual_panel.sh --left-can can_left --right-can can_right
#    或者分别启动两个单臂 GUI 窗口：
#    bash scripts/run_panel.sh --can-channel can_left  --namespace left_arm
#    bash scripts/run_panel.sh --can-channel can_right --namespace right_arm
```

可选快捷命令（可添加到 `~/.bashrc`）：
```bash
export PIPER_CONSOLE_DIR="$HOME/piper-linux-console"  # 按实际路径修改
alias piper-start='bash "$PIPER_CONSOLE_DIR/scripts/start_driver.sh" --arm-type piper_x'
alias piper-gui='bash "$PIPER_CONSOLE_DIR/scripts/run_panel.sh"'
```

---

## 安全注意事项

1. **只读启动**：打开上位机窗口默认处于只读监视状态，不会自动使能电机或接管控制权；必须进入 CAN 模式并手动点击「开始控制」才允许移动。
2. **随时急停保持**：点击「停止并保持使能」或按键盘 **`Esc`** 会请求按当前实测位置保持使能（**不会撤掉电机力矩**）。
3. **失能/断电前托稳机械臂**：失能或断电会撤掉支撑力矩，操作前务必用手托稳或先回零停放。
4. **重力补偿负载核对**：开启重力补偿手拖前，务必确认机械臂水平安装、装有原装夹爪，并如实填写末端相机/支架总质量与相对法兰中心的质心偏移（单位 mm，Z+ 朝夹爪方向）；参数偏差过大可能导致缓慢漂移。

---

## 目录结构

```text
piper-linux-console/
├── console/
│   ├── piper_models.py            # 共享：PiPER 全系列型号注册表与官方关节限位
│   ├── piperx_ik.py               # 共享：PiPER 全系列 6 轴正/逆运动学求解器（FK/IK）
│   ├── piperx_controller.py       # 共享：独立 50 Hz 控制状态机、限位、六轴同步插补与安全看门狗
│   ├── piperx_transport.py        # 共享：ROS 2 通信、pyAgxArm 模式/夹爪子进程与 DemoTransport
│   ├── piperx_startup.py          # 共享：按 (can_port, namespace) 隔离的驱动锁与防冲突检查
│   ├── piperx_auto_home.py        # 共享：驱动启动后自动安全归零模块
│   ├── piperx_control_panel.py    # 单臂 GUI 主程序（PyQt5 单臂控制台，含实时位姿与位姿 IK）
│   └── piper_dual_panel.py        # 双臂 GUI 主程序（PyQt5 双臂控制台）
├── scripts/
│   ├── setup_can.sh               # 通用 SocketCAN 接口配置脚本
│   ├── install_driver.sh          # 上游驱动拉取、补丁应用与 colcon 编译脚本
│   ├── start_driver.sh            # 单臂 ROS 2 驱动启动入口
│   ├── run_panel.sh               # 单臂 GUI 启动入口
│   ├── start_dual_driver.sh       # 双臂 ROS 2 驱动启动入口（left_arm + right_arm）
│   └── run_dual_panel.sh          # 双臂 GUI 启动入口
├── patches/
│   └── agx_arm_ros_piper_console.patch  # 基于 agx_arm_ros@5051114 的增强补丁
├── docs/
│   ├── control_panel_demo.png      # 单臂界面预览截图
│   ├── control_panel_ik_demo.png   # 末端位姿 IK 解算与控制界面截图
│   └── control_panel_dual_demo.png # 双臂集成界面预览截图
├── tests/                         # 离线单元测试与 Qt GUI 冒烟测试
└── licenses/                      # 第三方开源许可说明
```

---

## 运行离线测试

无需连接真机即可运行全部离线单元测试：

```bash
source /opt/ros/jazzy/setup.bash
# 如已安装增强版驱动，同时 source ros2_ws/install/setup.bash 以覆盖 SetGravity 测试
python3 -B -m unittest discover -s tests -p 'test_*.py' -v
```

---

## 致谢与许可

- 本项目以 **MIT License** 开源，详见 [LICENSE](LICENSE)。
- 底层驱动与通信协议基于松灵机器人开源项目：
  - [agilexrobotics/agx_arm_ros](https://github.com/agilexrobotics/agx_arm_ros)（MIT License，见 [licenses/agx_arm_ros-MIT.txt](licenses/agx_arm_ros-MIT.txt)）
  - [agilexrobotics/pyAgxArm](https://github.com/agilexrobotics/pyAgxArm)
