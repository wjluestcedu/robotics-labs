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
    <body name="base" pos="0 0 0.95">
      <geom type="box" size="0.05 0.05 0.05" rgba="0.3 0.3 0.35 1"/>
      <body name="link1" pos="0 0 0">
        <!-- 绕 Y 轴旋转：q=0 竖直向下，q=pi/2 水平向前 -->
        <joint name="shoulder" type="hinge" axis="0 -1 0" damping="0.15"/>
        <geom type="capsule" fromto="0 0 0 0 0 -0.4" size="0.025" mass="1.0" rgba="0.2 0.55 0.9 1"/>
        <!-- ↓↓↓ 嵌套子部件：肘关节 + 绿色小臂，接在 link1 末端 (0, 0, -0.4) ↓↓↓ -->
        <body name="link2" pos="0 0 -0.4">
          <joint name="elbow" type="hinge" axis="0 -1 0" damping="0.10"/>
          <geom type="capsule" fromto="0 0 0 0 0 -0.35" size="0.02" mass="0.6" rgba="0.2 0.8 0.5 1"/>
          <geom name="load" type="sphere" pos="0 0 -0.35" size="0.04" mass="0.5" rgba="0.95 0.45 0.2 1"/>
        </body>
      </body>
    </body>
  </worldbody>
  <actuator>
    <motor name="shoulder_motor" joint="shoulder" ctrlrange="-25 25"/>
    <motor name="elbow_motor" joint="elbow" ctrlrange="-15 15"/>
  </actuator>
</mujoco>
"""

def run_simulation(headless: bool = False, freq: float = 0.5, use_dref: bool = False):
# def run_simulation(headless: bool = False, target_j1: float = 60.0, target_j2: float = 45.0):

    model = mujoco.MjModel.from_xml_string(ARM_XML)
    data = mujoco.MjData(model)
    
    center = np.radians([60.0, 45.0])       # 肩、肘摆动中心角
    amp    = np.radians([30.0, 35.0])       # 肩 ±30°、肘 ±35° 摆动幅度
    phase  = np.array([0.0, np.pi / 2])     # 相位差 90°，末端划椭圆
    omega  = 2.0 * np.pi * freq
    kp = np.array([40.0, 20.0])                              # 肩刚度大，肘刚度小
    ki = np.array([20.0, 12.0])
    kd = np.array([4.0,  2.0])
    integral = np.zeros(2)                                   # 2 个关节各自独立的积分池 [0.0, 0.0]
    dt = model.opt.timestep
    
    t_log, q_log, ref_log, tau_log = [], [], [], []

    def step_pid():
        nonlocal integral
        # q  = data.qpos[:2].copy()                                # 一次读出 [肩角, 肘角]
        # dq = data.qvel[:2].copy()                                # 一次读出 [肩速, 肘速]
        # err = target_rad - q
        # integral = np.clip(integral + err * dt, -1.5, 1.5)       # np.clip = 向量版双向限幅夹子！
        # tau = np.clip(kp * err + ki * integral - kd * dq,[-25.0, -15.0], [25.0, 15.0])   # 肩限 ±25N·m，肘限 ±15N·m
        # data.ctrl[:2] = tau                                      # 一次下发两颗电机力矩
        # mujoco.mj_step(model, data)
        # return q, tau
        t = data.time
        q_ref  = center + amp * np.sin(omega * t + phase)
        dq_ref = amp * omega * np.cos(omega * t + phase)

        q  = data.qpos[:2].copy()
        dq = data.qvel[:2].copy()
        err   = q_ref - q
        d_err = (dq_ref - dq) if use_dref else (-dq)     # 对比开关：追目标速度 vs 死刹车！
        integral = np.clip(integral + err * dt, -1.5, 1.5)
        tau = np.clip(kp * err + ki * integral + kd * d_err, [-25.0, -15.0], [25.0, 15.0])
        data.ctrl[:2] = tau
        mujoco.mj_step(model, data)
        return q, q_ref, tau

    if headless:
        steps = int(6.0 / dt)
        for _ in range(steps):
            q, q_ref, tau = step_pid()
            t_log.append(data.time)
            q_log.append(np.degrees(q))
            ref_log.append(np.degrees(q_ref))
            tau_log.append(tau)

        q_arr   = np.array(q_log)                    # 1. 列表 → NumPy 数组
        ref_arr = np.array(ref_log)
        tau_arr = np.array(tau_log)

        out_png = pathlib.Path(__file__).with_name("two_link_sine1.png")
        fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(8, 6), sharex=True)

        # ax1.axhline(target_j1, linestyle="--", color="tab:blue", alpha=0.5, label=f"J1 Target ({target_j1:.0f} deg)")
        # ax1.plot(t_log, q_arr[:, 0], color="tab:blue", label="J1 Shoulder")
        # ax1.axhline(target_j2, linestyle="--", color="tab:green", alpha=0.5, label=f"J2 Target ({target_j2:.0f} deg)")
        # ax1.plot(t_log, q_arr[:, 1], color="tab:green", label="J2 Elbow")
        # ax1.set_ylabel("Angle (deg)")
        # ax1.set_title("W1 MuJoCo Two-Link Arm PID Response")
        # ax1.grid(True, alpha=0.3)
        # ax1.legend()
        ax1.plot(t_log, ref_arr[:, 0], "--", color="tab:blue", alpha=0.5, label="J1 Target")
        ax1.plot(t_log, q_arr[:, 0], color="tab:blue", label="J1 Shoulder")
        ax1.plot(t_log, ref_arr[:, 1], "--", color="tab:green", alpha=0.5, label="J2 Target")
        ax1.plot(t_log, q_arr[:, 1], color="tab:green", label="J2 Elbow")
        ax1.set_ylabel("Angle (deg)")
        ax1.set_title(f"Two-Link Sine Tracking (f={freq}Hz, use_dref={use_dref})")
        ax1.grid(True, alpha=0.3)
        ax1.legend()


        ax2.plot(t_log, tau_arr[:, 0], color="tab:blue", label="J1 Shoulder Torque (N*m)")
        ax2.plot(t_log, tau_arr[:, 1], color="tab:green", label="J2 Elbow Torque (N*m)")
        ax2.set_xlabel("Time (s)")
        ax2.set_ylabel("Torque (N*m)")
        ax2.grid(True, alpha=0.3)
        ax2.legend()

        fig.tight_layout()
        fig.savefig(out_png, dpi=140)
        plt.close(fig)

        # print(f"J1 Shoulder -> Final angle: {q_arr[-1, 0]:.2f} deg (target {target_j1:.1f}), Final torque: {tau_arr[-1, 0]:.2f} N*m")
        # print(f"J2 Elbow    -> Final angle: {q_arr[-1, 1]:.2f} deg (target {target_j2:.1f}), Final torque: {tau_arr[-1, 1]:.2f} N*m")
        # print(f"Saved plot to: {out_png}")
        err_deg = ref_arr - q_arr
        rmse_j1 = np.sqrt(np.mean(err_deg[500:, 0] ** 2))
        rmse_j2 = np.sqrt(np.mean(err_deg[500:, 1] ** 2))
        print(
            f"Freq={freq}Hz, use_dref={use_dref} | "
            f"RMSE J1={rmse_j1:.2f} deg, J2={rmse_j2:.2f} deg | "
            f"PeakTau J1={np.max(np.abs(tau_arr[:, 0])):.2f}, J2={np.max(np.abs(tau_arr[:, 1])):.2f} N*m"
        )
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
    # parser.add_argument("--j1", type=float, default=60.0)
    # parser.add_argument("--j2", type=float, default=90.0)
    parser.add_argument("--freq", type=float, default=0.5, help="正弦轨迹频率 (Hz)")
    parser.add_argument("--use_dref", action="store_true", help="开启目标速度追踪 kd*(dq_ref - dq)")
    args = parser.parse_args()
    # run_simulation(headless=args.headless, target_j1=args.j1, target_j2=args.j2)
    run_simulation(headless=args.headless, freq=args.freq, use_dref=args.use_dref)