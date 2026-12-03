# Robotics Labs · D 盘开发环境说明

本目录用于存放 W1–W48 机器人软硬件转型实战代码与环境配置，**所有工具链、Python 解释器、包缓存与仿真依赖均统一整理在 D 盘**，不占用 C 盘空间，也不散落在 D 盘根目录。

---

## 1. D 盘目录结构

```text
D:\
├── software\
│   └── RoboticsEnv\                 # 所有开发工具、解释器与缓存统一存放处
│       ├── cache\
│       │   ├── uv\                  # uv 下载缓存 (UV_CACHE_DIR)
│       │   └── pip\                 # pip 下载缓存 (PIP_CACHE_DIR)
│       ├── python\                  # uv 管理的独立 Python 3.12 (UV_PYTHON_INSTALL_DIR)
│       ├── toolchain\
│       │   └── w64devkit\           # 便携版 C/C++ 工具链 (gcc / g++ / gdb / make)
│       ├── wsl\                     # 预留：后续 WSL2 Ubuntu-24.04 虚拟磁盘存放目录
│       └── STM32CubeIDE\            # 建议：W4/W5 安装 STM32CubeIDE 时选此路径
└── antigravity\
    └── project\
        ├── 机器人转型计划\          # 转型路线图、周计划、项目设计文档
        └── robotics-labs\           # 本实验代码仓库
            ├── .venv\               # 项目独立 Python 3.12 虚拟环境
            ├── .vscode\             # VS Code 解释器与 gcc 路径配置
            └── w1_mujoco_quickstart\
                └── pendulum_pd.py   # W1 单连杆机械臂 PID + MuJoCo 仿真
```

---

## 2. 常用命令（W1–W3 立刻可用）

### 激活 Python 虚拟环境
```powershell
cd D:\antigravity\project\robotics-labs
.\.venv\Scripts\Activate.ps1
```

### 运行 W1 MuJoCo 3D 机械臂仿真
```powershell
# 弹窗看 3D 实时运动（推荐）
D:\antigravity\project\robotics-labs\.venv\Scripts\python.exe D:\antigravity\project\robotics-labs\w1_mujoco_quickstart\pendulum_pd.py

# 仅跑仿真并生成响应曲线图 step_response.png
D:\antigravity\project\robotics-labs\.venv\Scripts\python.exe D:\antigravity\project\robotics-labs\w1_mujoco_quickstart\pendulum_pd.py --headless
```

### C/C++ 编译与 GDB 调试（W2–W3）
`D:\software\RoboticsEnv\toolchain\w64devkit\bin` 已加入用户 `PATH`（新开终端生效）：
```powershell
gcc -g -Wall main.c -o main.exe
gdb .\main.exe
make
```

---

## 3. 后续软件安装指引（不占 C 盘）

### A. 安装 WSL2 Ubuntu 24.04 到 D 盘（W4 / W32 需要 Linux 与 ROS2 时再用）
> W1–W3 用 Windows 原生 Python 3.12 + MuJoCo + w64devkit (`gcc`/`gdb`/`make`) 已 100% 够用。需要启用 WSL2 时，请用**管理员身份**打开 PowerShell 执行：

1. 启用 WSL 并重启电脑：
   ```powershell
   wsl --install --no-distribution
   ```
2. 重启后，将 Ubuntu-24.04 直接导入/安装到 `D:\software\RoboticsEnv\wsl\Ubuntu-24.04`（避免默认写入 C 盘）：
   ```powershell
   # 先在默认位置装好后一键迁移到 D 盘（或使用 --location 参数，视系统版本而定）
   wsl --install -d Ubuntu-24.04
   # 如发现 vhdx 在 C 盘，执行导出再按 D 盘路径重导即可：
   wsl --export Ubuntu-24.04 D:\software\RoboticsEnv\wsl\ubuntu2404.tar
   wsl --unregister Ubuntu-24.04
   wsl --import Ubuntu-24.04 D:\software\RoboticsEnv\wsl\Ubuntu-24.04 D:\software\RoboticsEnv\wsl\ubuntu2404.tar --version 2
   del D:\software\RoboticsEnv\wsl\ubuntu2404.tar
   ```
3. 进入 Ubuntu 后安装 Linux 编译工具链：
   ```bash
   sudo apt update && sudo apt install -y build-essential gdb git
   ```

### B. 安装 STM32CubeIDE（W5 开发板到手前安装）
从 ST 官网下载安装包后，安装向导选择路径时请手动改为：
`D:\software\RoboticsEnv\STM32CubeIDE\`
