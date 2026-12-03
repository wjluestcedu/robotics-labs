"""
W1 起步实战：MuJoCo 机械臂关节 PD/PID 控制仿真
用法：
  1) 弹窗看 3D 实时动画：python pendulum_pd.py
  2) 仅跑物理仿真并保存响应曲线图：python pendulum_pd.py --headless
"""
import argparse
import math
import pathlib
import time

import matplotlib.pyplot as plt
import mujoco
import numpy as np

# 单连杆机械臂 MJCF 物理模型（受重力影响，0° 竖直下垂，90° 水平抬起）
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


def run_simulation(headless: bool = False, target_deg: float = 90.0, kp: float = 35.0, ki: float = 18.0, kd: float = 3.5):
    model = mujoco.MjModel.from_xml_string(ARM_XML)
    data = mujoco.MjData(model)

    target_rad = math.radians(target_deg)
    dt = model.opt.timestep

    integral = 0.0
    t_log, q_log, ref_log, tau_log = [], [], [], []
    tp_log, ti_log, td_log = [], [], []

    def step_pid():
        nonlocal integral
        q = float(data.qpos[0])
        dq = float(data.qvel[0])
        err = target_rad - q
        integral = max(-1.5, min(1.5, integral + err * dt))
        tau_p = kp * err
        tau_i = ki * integral
        tau_d = -kd * dq
        tau = max(-25.0, min(25.0, tau_p + tau_i + tau_d))
        data.ctrl[0] = tau
        mujoco.mj_step(model, data)
        return q, tau, tau_p, tau_i, tau_d
       

    if headless:
        steps = int(4.0 / dt)
        for _ in range(steps):
            q, tau, tau_p, tau_i, tau_d = step_pid()
            t_log.append(data.time)
            q_log.append(math.degrees(q))
            ref_log.append(target_deg)
            tau_log.append(tau)
            tp_log.append(tau_p)
            ti_log.append(tau_i)
            td_log.append(tau_d)

        q_arr   = np.array(q_log)                    # 1. 列表 → NumPy 数组
        tau_arr = np.array(tau_log)
        err_arr = target_deg - q_arr                 # 2. 整列相减：瞬间算出 2000 个时刻的误差！

        out_png = pathlib.Path(__file__).with_name("step_response.png")
        fig, (ax1, ax2, ax3) = plt.subplots(3, 1, figsize=(7, 7), sharex=True)
        ax1.plot(t_log, ref_log, "--", label=f"Target ({target_deg:.1f} deg)")
        ax1.plot(t_log, q_log, label=f"Actual (Kp={kp}, Ki={ki}, Kd={kd})", color="tab:blue")
        ax1.set_ylabel("Angle (deg)")
        ax1.set_title("W1 MuJoCo Single-Joint PID Step Response")
        ax1.grid(True, alpha=0.3)
        ax1.legend()

        ax2.plot(t_log, tp_log, linestyle="--", linewidth=1.0, alpha=0.8, label="P term")
        ax2.plot(t_log, ti_log, linestyle="--", linewidth=1.0, alpha=0.8, label="I term")
        ax2.plot(t_log, td_log, linestyle="--", linewidth=1.0, alpha=0.8, label="D term")
        ax2.plot(t_log, tau_log, linewidth=2.2, color="tab:orange", label="Motor Torque (N*m)")
        ax2.set_ylabel("Torque (N*m)")
        ax2.grid(True, alpha=0.3)
        ax2.legend()

        ax3.plot(t_log, err_arr, color="tab:red", label="Tracking Error (deg)")
        ax3.axhspan(-2.0, 2.0, color="green", alpha=0.15, label="±2 deg tolerance")
        ax3.set_xlabel("Time (s)")
        ax3.set_ylabel("Error (deg)")
        ax3.grid(True, alpha=0.3)
        ax3.legend()

        
        fig.tight_layout()
        fig.savefig(out_png, dpi=140)
        plt.close(fig)
        rmse    = np.sqrt(np.mean(err_arr ** 2))     # 3. 均方根误差 (RMSE)，控制论文/面试常用指标
        sat_mask = np.abs(tau_arr) >= 24.99          # 4. 条件掩码：挑出触发 25N·m 限流保护的点 (True/False)
        sat_ms   = np.sum(sat_mask) * dt * 1000.0    #    统计饱和持续了多少毫秒！
        ss_err   = np.mean(np.abs(err_arr[-250:]))   # 5. 切片 [-250:] = 取最后 250 个点 (0.5秒) 算稳态误差  
        overshoot = max(0.0, max(q_log) - target_deg)
        peak_tau = max(abs(x) for x in tau_log)
        print(f"Overshoot: {overshoot:.2f} deg")
        print(f"Peak torque: {peak_tau:.2f} N*m")
        print(f"Final angle: {q_log[-1]:.2f} deg (target: {target_deg:.1f} deg)")
        print(f"Final torque: {tau_log[-1]:.2f} N*m")
        print(f"RMSE: {rmse:.3f} deg")
        print(f"Steady-state error (last 0.5s): {ss_err:.3f} deg")
        print(f"Torque saturation duration: {sat_ms:.1f} ms")
        print(f"Saved plot to: {out_png}")
        
    else:
        from mujoco import viewer as mj_viewer

        print("3D 窗口已打开！按 Space 暂停/继续，拖动鼠标可旋转视角，关闭窗口退出。")
        with mj_viewer.launch_passive(model, data) as viewer:
            while viewer.is_running():
                step_start = time.time()
                step_pid()
                viewer.sync()
                remain = dt - (time.time() - step_start)
                if remain > 0:
                    time.sleep(remain)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--headless", action="store_true", help="无窗口运行并保存阶跃响应曲线图")
    parser.add_argument("--target", type=float, default=90.0)
    parser.add_argument("--kp", type=float, default=35.0)
    parser.add_argument("--ki", type=float, default=18.0)
    parser.add_argument("--kd", type=float, default=3.5)
    args = parser.parse_args()
    run_simulation(headless=args.headless, target_deg=args.target, kp=args.kp, ki=args.ki, kd=args.kd)
