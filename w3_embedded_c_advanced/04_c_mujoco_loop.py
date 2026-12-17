r"""
W3-Weekend Lab 04: Python ctypes 加载 C 动态库 (pid_ctrl.dll) 驱动 MuJoCo 虚拟关节

用法：
  1) 无窗口运行仿真，对比滤波效果并保存曲线图：
     ..\.venv\Scripts\python.exe 04_c_mujoco_loop.py --headless
  2) 弹窗看 3D 实时机械臂（由你的 C 代码控制！）：
     ..\.venv\Scripts\python.exe 04_c_mujoco_loop.py
"""
import argparse
import ctypes
import math
import pathlib
import sys
import time

import matplotlib.pyplot as plt
import mujoco
import numpy as np

# 复用 W1 单连杆机械臂 MJCF 物理模型（受重力影响，0° 竖直下垂，90° 水平抬起）
ARM_XML = """
<mujoco model="single_joint_arm">
  <option timestep="0.002" gravity="0 0 -9.81"/>
  <visual>
    <headlight ambient="0.5 0.5 0.5"/>
  </visual>
  <worldbody>
    <light pos="0 -2 3" dir="0 1 -1"/>
    <geom name="floor" type="plane" size="2 2 0.1" rgba="0.2 0.25 0.3 1"/>
    <body name="base" pos="0 0 0.6">
      <geom type="box" size="0.05 0.05 0.05" rgba="0.3 0.3 0.35 1"/>
      <body name="link1" pos="0 0 0">
        <!-- 绕 Y 轴旋转：q=0 竖直向下，q=pi/2 水平向前 -->
        <joint name="shoulder" type="hinge" axis="0 -1 0" damping="0.15"/>
        <geom type="capsule" fromto="0 0 0 0 0 -0.4" size="0.025" mass="1.0" rgba="0.2 0.55 0.9 1"/>
        <geom name="load" type="sphere" pos="0 0 -0.4" size="0.045" mass="0.8" rgba="0.95 0.45 0.2 1"/>
      </body>
    </body>
  </worldbody>
  <actuator>
    <motor name="shoulder_motor" joint="shoulder" ctrlrange="-25 25"/>
  </actuator>
</mujoco>
"""


class PidCtrl(ctypes.Structure):
    """与 pid_ctrl.h 中的 pid_ctrl_t 内存布局 1:1 对齐"""
    _fields_ = [
        ("kp", ctypes.c_float),
        ("ki", ctypes.c_float),
        ("kd", ctypes.c_float),
        ("dt", ctypes.c_float),
        ("i_limit", ctypes.c_float),
        ("out_limit", ctypes.c_float),
        ("lpf_alpha", ctypes.c_float),
        ("integral", ctypes.c_float),
        ("dq_filt", ctypes.c_float),
        ("last_p", ctypes.c_float),
        ("last_i", ctypes.c_float),
        ("last_d", ctypes.c_float),
    ]


def load_pid_library(dll_path: pathlib.Path):
    if not dll_path.exists():
        print(f"[ERROR] 找不到动态库: {dll_path}")
        print("请先在 w3_embedded_c_advanced 目录下执行以下命令编译 C 代码：")
        print("  gcc -shared -O2 -Wall -Wextra -std=c11 pid_ctrl.c -o pid_ctrl.dll")
        sys.exit(1)

    lib = ctypes.CDLL(str(dll_path))
    lib.pid_init.argtypes = [
        ctypes.POINTER(PidCtrl),
        ctypes.c_float,
        ctypes.c_float,
        ctypes.c_float,
        ctypes.c_float,
        ctypes.c_float,
        ctypes.c_float,
        ctypes.c_float,
    ]
    lib.pid_init.restype = None

    lib.pid_step.argtypes = [
        ctypes.POINTER(PidCtrl),
        ctypes.c_float,
        ctypes.c_float,
        ctypes.c_float,
    ]
    lib.pid_step.restype = ctypes.c_float
    return lib


def run_simulation(
    headless: bool = False,
    target_deg: float = 90.0,
    alpha: float = 0.20,
    noise_std: float = 0.8,
    dll_path: pathlib.Path | None = None,
    out_png: pathlib.Path | None = None,
):
    if dll_path is None:
        dll_path = pathlib.Path(__file__).with_name("pid_ctrl.dll")
    if out_png is None:
        out_png = pathlib.Path(__file__).with_name("c_mujoco_response.png")

    lib = load_pid_library(dll_path)

    model = mujoco.MjModel.from_xml_string(ARM_XML)
    data = mujoco.MjData(model)
    dt = float(model.opt.timestep)
    target_rad = math.radians(target_deg)

    ctrl = PidCtrl()
    lib.pid_init(
        ctypes.byref(ctrl),
        ctypes.c_float(35.0),   # kp
        ctypes.c_float(18.0),   # ki
        ctypes.c_float(3.5),    # kd
        ctypes.c_float(dt),     # 0.002 s
        ctypes.c_float(1.5),    # i_limit
        ctypes.c_float(25.0),   # out_limit
        ctypes.c_float(alpha),  # lpf_alpha
    )

    rng = np.random.default_rng(42)

    def step_c_controller():
        q = float(data.qpos[0])
        dq_true = float(data.qvel[0])
        dq_meas = dq_true + (float(rng.normal(0.0, noise_std)) if noise_std > 0.0 else 0.0)

        # 调用 C 动态库计算力矩
        tau = float(
            lib.pid_step(
                ctypes.byref(ctrl),
                ctypes.c_float(target_rad),
                ctypes.c_float(q),
                ctypes.c_float(dq_meas),
            )
        )
        data.ctrl[0] = tau
        mujoco.mj_step(model, data)
        return q, dq_true, dq_meas, float(ctrl.dq_filt), tau, float(ctrl.last_p), float(ctrl.last_i), float(ctrl.last_d)

    if headless:
        steps = int(4.0 / dt)
        t_log, q_log, ref_log = [], [], []
        dq_true_log, dq_meas_log, dq_filt_log = [], [], []
        tau_log, tp_log, ti_log, td_log = [], [], [], []

        for _ in range(steps):
            q, dq_true, dq_meas, dq_filt, tau, tp, ti, td = step_c_controller()
            t_log.append(float(data.time))
            q_log.append(math.degrees(q))
            ref_log.append(target_deg)
            dq_true_log.append(dq_true)
            dq_meas_log.append(dq_meas)
            dq_filt_log.append(dq_filt)
            tau_log.append(tau)
            tp_log.append(tp)
            ti_log.append(ti)
            td_log.append(td)

        q_arr = np.array(q_log)
        err_arr = target_deg - q_arr
        dq_true_arr = np.array(dq_true_log)
        dq_meas_arr = np.array(dq_meas_log)
        dq_filt_arr = np.array(dq_filt_log)

        fig, (ax1, ax2, ax3) = plt.subplots(3, 1, figsize=(7.5, 7.5), sharex=True)
        ax1.plot(t_log, ref_log, "--", label=f"Target ({target_deg:.1f} deg)")
        ax1.plot(t_log, q_log, color="tab:blue", label=f"C-DLL Actual (alpha={alpha:.2f})")
        ax1.set_ylabel("Angle (deg)")
        ax1.set_title("W3 Lab 04: Embedded C (.dll) <-> MuJoCo SIL Closed-Loop")
        ax1.grid(True, alpha=0.3)
        ax1.legend()

        ax2.plot(t_log, dq_meas_arr, color="lightgray", linewidth=0.9, label="Raw Noisy dq_meas")
        ax2.plot(t_log, dq_filt_arr, color="tab:blue", linewidth=1.6, label="C-LPF Filtered dq_filt")
        ax2.plot(t_log, dq_true_arr, "--", color="tab:green", linewidth=1.2, label="True dq")
        ax2.set_ylabel("Velocity (rad/s)")
        ax2.grid(True, alpha=0.3)
        ax2.legend()

        ax3.plot(t_log, tp_log, "--", linewidth=1.0, alpha=0.8, label="P term")
        ax3.plot(t_log, ti_log, "--", linewidth=1.0, alpha=0.8, label="I term")
        ax3.plot(t_log, td_log, "--", linewidth=1.0, alpha=0.8, label="D term")
        ax3.plot(t_log, tau_log, color="tab:orange", linewidth=2.0, label="C-DLL Torque (N*m)")
        ax3.set_xlabel("Time (s)")
        ax3.set_ylabel("Torque (N*m)")
        ax3.grid(True, alpha=0.3)
        ax3.legend()

        fig.tight_layout()
        fig.savefig(out_png, dpi=140)
        plt.close(fig)

        ss_err = float(np.mean(np.abs(err_arr[-250:])))
        peak_tau = float(np.max(np.abs(tau_log)))
        raw_noise_rms = float(np.sqrt(np.mean((dq_meas_arr - dq_true_arr) ** 2)))
        lpf_noise_rms = float(np.sqrt(np.mean((dq_filt_arr - dq_true_arr) ** 2)))

        print(f"Final angle: {q_log[-1]:.2f} deg (target: {target_deg:.1f} deg)")
        print(f"Steady-state error (last 0.5s): {ss_err:.3f} deg")
        print(f"Peak torque: {peak_tau:.2f} N*m | Final torque: {tau_log[-1]:.2f} N*m")
        print(f"Velocity noise RMS: raw={raw_noise_rms:.3f} rad/s -> C-LPF={lpf_noise_rms:.3f} rad/s")
        print(f"Saved plot to: {out_png}")

        if abs(q_log[-1]) < 5.0 and abs(target_deg) > 10.0:
            print("[INFO] 机械臂还没抬起来：请先打开 pid_ctrl.c 补全 TODO 1 和 TODO 2 并重新编译 pid_ctrl.dll！")
            sys.exit(2)

        assert abs(q_log[-1] - target_deg) < 1.5, f"Final angle {q_log[-1]:.2f} did not converge to {target_deg}"
        assert ss_err < 0.5, f"Steady-state error too large: {ss_err:.3f}"
        if noise_std > 0.0 and alpha < 0.5:
            assert lpf_noise_rms < 0.5 * raw_noise_rms, "C-LPF did not attenuate velocity noise as expected"
        print("[PASS] C-DLL <-> MuJoCo SIL closed-loop verified!")

    else:
        from mujoco import viewer as mj_viewer

        print("3D 窗口已打开！此刻是由你的 C 动态库 (pid_ctrl.dll) 实时驱动机械臂。按 Space 暂停，关闭窗口退出。")
        with mj_viewer.launch_passive(model, data) as viewer:
            while viewer.is_running():
                step_start = time.time()
                step_c_controller()
                viewer.sync()
                remain = dt - (time.time() - step_start)
                if remain > 0:
                    time.sleep(remain)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--headless", action="store_true", help="无窗口运行并保存波形对比图")
    parser.add_argument("--target", type=float, default=90.0)
    parser.add_argument("--alpha", type=float, default=0.20)
    parser.add_argument("--noise", type=float, default=0.8)
    parser.add_argument("--dll", type=pathlib.Path, default=None)
    parser.add_argument("--out", type=pathlib.Path, default=None)
    args = parser.parse_args()
    run_simulation(
        headless=args.headless,
        target_deg=args.target,
        alpha=args.alpha,
        noise_std=args.noise,
        dll_path=args.dll,
        out_png=args.out,
    )
