# Robotics Labs · 机器人软硬件工程实战仓库

> 从汽车电子（5G-TBOX / 射频硬件 / 车规量产）向 **人形 / 具身智能机器人软硬件工程师** 转型的工程实验与作品集仓库。
> 技术路线：**70% 硬件与嵌入式（STM32 / FreeRTOS / CAN-FD 硬同步 / 4 层 PCB / FOC 关节与 Sim2Real）+ 30% 仿真与具身智能（MuJoCo / ROS2 / LeRobot）**。

---

## 1. 学习与作品进度（W1–W48）

| 阶段 | 周次 | 目录 / 核心产出 | 状态 |
|---|---|---|---|
| **阶段 0 · 编程与仿真地基** | **W1** | [`w1_mujoco_quickstart/`](./w1_mujoco_quickstart/)：MuJoCo 单/双连杆建模、3 通道 PID 示波器、动力学耦合、正弦追踪与速度前馈 | ✅ 已完成 |
| **阶段 0 · 嵌入式 C 核心（一）** | **W2** | [`w2_embedded_c/`](./w2_embedded_c/)：指针内存布局、SPSC 静态环形缓冲区（`ringbuf.c/.h` + 边界单测）、GDB 内存抓虫、串口命令解析器 | ✅ 已完成 |
| **阶段 0 · 嵌入式 C 核心（二）** | **W3** | [`w3_embedded_c_advanced/`](./w3_embedded_c_advanced/)：寄存器位操作宏、`#pragma pack` 与 CAN 大小端打包、函数指针表驱动状态机（含 Guard/Fault 锁存）、C 离散 PID+低通滤波 `.dll` ↔ MuJoCo SIL 闭环 | ✅ 已完成 |
| 阶段 0 · 交叉编译与串口遥测 | W4–W5 | AI 读 Datasheet 防幻觉核查、Nucleo-G474RE 开箱与串口二进制遥测闭环 | 📋 计划中 |
| 阶段 1 · 嵌入式与 P1 | W6–W19 | STM32G474 + FreeRTOS + **P1 CAN-FD 具身同步感知节点（4 层 PCB + 相机硬触发 + Jitter 分析）** | 📋 计划中 |
| 阶段 2 · 电机与 P2 | W20–W31 | 功率电子 + **P2 FOC 关节驱动板（4 层板 + MIT 协议 + MuJoCo Sim2Real 参数辨识）** | 📋 计划中 |
| 阶段 3 · 系统与 P3/P4 | W32–W41 | **P3 SO-101 + ROS2 (`ros2_control`) + ESP32 micro-ROS**；**P4 LeRobot 硬件消融 + 大小脑架构评审** | 📋 计划中 |

---

## 2. W1 实战成果：MuJoCo 物理仿真与关节控制实验

### 实验 1 · 单关节 3 通道 PID 软件示波器（[`pendulum_pd.py`](./w1_mujoco_quickstart/pendulum_pd.py)）
- 搭建受重力单连杆 MJCF 模型（连杆 1.0 kg / 0.4 m + 末端负载 0.8 kg，水平 90° 理论重力矩 **5.10 N·m**），拆分实时观测 `P / I / D` 三项力矩贡献与 `±2°` 误差带。
- **关键实测结果（Target = 90.0°，Kp=35, Ki=18, Kd=3.5）**：
  - 终态角度 **`89.82°`**，稳态误差（后 0.5 s）**`0.209°`**，超调 **`0.00°`**；
  - 起步前 **`64.0 ms`** 触碰电机 `25.0 N·m` 饱和上限（平顶限流），70 ms 后由 D 项反向阻尼拉回；稳态时 P/D 归零，由 I 项独自托住 **`5.10 N·m`** 重力。

![W1 Single-Joint 3-Channel PID Step Response](./w1_mujoco_quickstart/step_response.png)

---

### 实验 2 · 双关节 MJCF 父子装配树与重力耦合验证（[`two_link_arm.py`](./w1_mujoco_quickstart/two_link_arm.py)）
- 基于嵌套 `<body>` 构建肩（±25 N·m）+ 肘（±15 N·m）双关节机械臂，采用 NumPy 向量化 PID 同步驱动，对比相同肩角（60°）下不同肘部姿态的负载耦合：

| 对照组 | 姿态配置 | 肩关节 J1 稳态力矩 | 肘关节 J2 稳态力矩 | 硬件选型启发 |
|---|---|---:|---:|---|
| 实验 A | `J1=60°, J2=0°`（小臂笔直伸直，力臂最长） | **7.71 N·m** | **2.33 N·m** | 近端扭矩需求为远端 **3 倍+** |
| 实验 B | `J1=60°, J2=90°`（小臂上折 90° 往回收） | **6.79 N·m** | **1.39 N·m** | 远端每克减重均通过长力臂大幅降低近端能耗 |

![W1 Two-Link Arm PID Coupling Response](./w1_mujoco_quickstart/two_link_response.png)

---

### 实验 3 · 动态正弦椭圆追踪、速度前馈与高频带宽极限（[`two_link_sine.py`](./w1_mujoco_quickstart/two_link_sine.py)）
- 令肩、肘按相位差 90° 的正弦曲线运动（末端划出李萨茹椭圆），对比旧版纯速度阻尼 `-kd * dq` 与完整误差微分 `+kd * (dq_ref - dq)`，并实测频率 ×3 时惯性力矩按 $f^2$（×9）飙升导致的饱和与带宽衰减：

| 实验组 | 频率与控制律 | 稳态 RMSE（J1 / J2） | 稳态峰值力矩（跳过前 1s） | 物理现象 |
|---|---|---:|---:|---|
| ① 0.5 Hz 旧版 | `-kd * dq`（未追目标速度） | `7.68° / 11.14°` | — | 等价于高速跟车拉手刹，被迫严重滞后 |
| ② 0.5 Hz 新版 | `+kd * (dq_ref - dq)` | **`2.27° / 3.41°`** | **`8.49 / 3.69 N·m`** | 跟踪误差直降 **70%（缩小 3 倍+）**，轻松不饱和 |
| ③ 1.5 Hz 高频 | `+kd * (dq_ref - dq)` | **`21.56° / 12.95°`** | **`25.00 / 12.57 N·m`** | 惯性力矩 ×9，J1 每周期持续平顶饱和、显著滞后 |

![W1 Two-Link Sine Tracking Bandwidth Limit at 1.5Hz](./w1_mujoco_quickstart/two_link_sine.png)

---

### W3 实战成果：嵌入式 C 动态库 (`.dll`) ↔ MuJoCo SIL 闭环
- 完成 W3 全部 4 项嵌入式 C 实验：[`01_reg_bitops.c`](./w3_embedded_c_advanced/01_reg_bitops.c)（寄存器位操作宏与 `REG32` 映射）、[`02_struct_pack_endian.c`](./w3_embedded_c_advanced/02_struct_pack_endian.c)（`#pragma pack(1)` 与 CAN Motorola 大小端打包）、[`03_state_machine.c`](./w3_embedded_c_advanced/03_state_machine.c)（二维函数指针表驱动状态机与 Guard/Fault 锁存）、以及 [`pid_ctrl.c`](./w3_embedded_c_advanced/pid_ctrl.c)/[`pid_ctrl.h`](./w3_embedded_c_advanced/pid_ctrl.h) + [`04_c_mujoco_loop.py`](./w3_embedded_c_advanced/04_c_mujoco_loop.py)（软件在环 SIL 闭环）。
- **C-DLL ↔ MuJoCo SIL 实测结果（Target = 90.0°，`alpha = 0.20`，注入 0.8 rad/s 测速噪声）**：
  - 终态角度 **`90.82°`**，最后 0.5 s 稳态误差 **`0.364°`**，稳态力矩 **`3.42 N·m`**；
  - 速度毛刺经 C 一阶低通滤波器（LPF）后，速度噪声 RMS 从 **`0.803 rad/s`** 降至 **`0.310 rad/s`**（噪声削减约 **61%**）。

![W3 Embedded C DLL MuJoCo SIL Response](./w3_embedded_c_advanced/c_mujoco_response.png)

---

## 3. 本地开发环境与目录规范（全 D 盘部署）

本机所有工具链、Python 3.12 解释器、缓存与仿真依赖均统一整理在 D 盘，不占用 C 盘空间：

```text
D:\
├── software\
│   └── RoboticsEnv\                 # 工具链、解释器与下载缓存统一归档
│       ├── cache\{uv, pip, matplotlib}\
│       ├── python\                  # uv 管理的独立 Python 3.12 (UV_PYTHON_INSTALL_DIR)
│       ├── toolchain\w64devkit\     # 便携版 C/C++ 工具链 (gcc / g++ / gdb / make)
│       ├── wsl\                     # 预留：后续 WSL2 Ubuntu-24.04 虚拟磁盘
│       └── STM32CubeIDE\            # 预留：W5 安装路径
└── workspace\03_robotics\robotics-labs\
    ├── .venv\                       # Python 3.12 独立虚拟环境 (mujoco / numpy / scipy / control / python-can)
    ├── w1_mujoco_quickstart\        # W1 仿真脚本与波形产出
    ├── w2_embedded_c\               # W2 指针、SPSC Ring Buffer、GDB 抓虫与串口命令解析
    └── w3_embedded_c_advanced\      # W3 寄存器位操作、结构体对齐/大小端、状态机与 C-MuJoCo
```

### 快速运行命令
```powershell
# 1. 激活虚拟环境
cd D:\workspace\03_robotics\robotics-labs
.\.venv\Scripts\Activate.ps1

# 2. 弹窗查看 3D 实时双关节正弦椭圆追踪
python .\w1_mujoco_quickstart\two_link_sine.py --freq 0.5 --use_dref

# 3. 无窗口生成示波器曲线图
python .\w1_mujoco_quickstart\pendulum_pd.py --headless --target 90
```

### 后续工具 D 盘安装备忘（W4–W5）
- **WSL2 Ubuntu-24.04（W4 / W32 用）**：管理员 PowerShell 先 `wsl --install --no-distribution` 并重启，之后安装并导入至 `D:\software\RoboticsEnv\wsl\Ubuntu-24.04`：
  ```powershell
  wsl --install -d Ubuntu-24.04
  wsl --export Ubuntu-24.04 D:\software\RoboticsEnv\wsl\ubuntu2404.tar
  wsl --unregister Ubuntu-24.04
  wsl --import Ubuntu-24.04 D:\software\RoboticsEnv\wsl\Ubuntu-24.04 D:\software\RoboticsEnv\wsl\ubuntu2404.tar --version 2
  del D:\software\RoboticsEnv\wsl\ubuntu2404.tar
  ```
- **STM32CubeIDE（W5 用）**：安装路径指定为 `D:\software\RoboticsEnv\STM32CubeIDE\`。
