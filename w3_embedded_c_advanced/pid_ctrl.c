/*
 * W3-Weekend Lab 04: 嵌入式 C 离散 PID + 一阶低通滤波器 (编译为 .dll 驱动 MuJoCo)
 *
 * 编译为动态库 (在 robotics-labs\w3_embedded_c_advanced 目录下):
 *   gcc -shared -O2 -Wall -Wextra -std=c11 pid_ctrl.c -o pid_ctrl.dll
 *
 * 运行 Python ctypes + MuJoCo 闭环:
 *   ..\.venv\Scripts\python.exe 04_c_mujoco_loop.py --headless
 *   ..\.venv\Scripts\python.exe 04_c_mujoco_loop.py           (弹窗看 3D 实时机械臂)
 */

#include "pid_ctrl.h"
#include <stddef.h>

static float clampf(float x, float lo, float hi) {
    if (x < lo) {
        return lo;
    }
    if (x > hi) {
        return hi;
    }
    return x;
}

PID_API void pid_init(pid_ctrl_t *ctrl,
                      float kp, float ki, float kd,
                      float dt, float i_limit, float out_limit,
                      float lpf_alpha) {
    if (ctrl == NULL) {
        return;
    }
    ctrl->kp        = kp;
    ctrl->ki        = ki;
    ctrl->kd        = kd;
    ctrl->dt        = dt;
    ctrl->i_limit   = i_limit;
    ctrl->out_limit = out_limit;
    ctrl->lpf_alpha = clampf(lpf_alpha, 0.01f, 1.0f);

    ctrl->integral  = 0.0f;
    ctrl->dq_filt   = 0.0f;
    ctrl->last_p    = 0.0f;
    ctrl->last_i    = 0.0f;
    ctrl->last_d    = 0.0f;
}

PID_API float pid_step(pid_ctrl_t *ctrl,
                       float target_rad,
                       float q_meas,
                       float dq_meas) {
    if (ctrl == NULL) {
        return 0.0f;
    }

    /*
     * TODO 1：用一阶低通滤波器 (LPF) 抹平编码器测速毛刺（1 行核心公式）：
     *   含义：新滤波速度 = alpha × 本次带噪测量 + (1 - alpha) × 上次平滑结果
     *   请补全这一行：
     *     ctrl->dq_filt = ctrl->lpf_alpha * dq_meas + (1.0f - ctrl->lpf_alpha) * ctrl->dq_filt;
     */
    ctrl->dq_filt = ctrl->lpf_alpha * dq_meas + (1.0f - ctrl->lpf_alpha) * ctrl->dq_filt;
    /*
     * TODO 2：写核心离散 PID 控制律（和 W1 Python 版完全一致，换成 C 语言）：
     *   请删掉下面 4 行占位代码，补全逻辑：
     *     float err = target_rad - q_meas;
     *     ctrl->integral = clampf(ctrl->integral + err * ctrl->dt,
     *                             -ctrl->i_limit, ctrl->i_limit);
     *     ctrl->last_p = ctrl->kp * err;
     *     ctrl->last_i = ctrl->ki * ctrl->integral;
     *     ctrl->last_d = -ctrl->kd * ctrl->dq_filt;
     *     return clampf(ctrl->last_p + ctrl->last_i + ctrl->last_d,
     *                   -ctrl->out_limit, ctrl->out_limit);
     */
    float err = target_rad - q_meas;
    ctrl->integral = clampf(ctrl->integral + err * ctrl->dt,
                            -ctrl->i_limit, ctrl->i_limit);
    ctrl->last_p = ctrl->kp * err;
    ctrl->last_i = ctrl->ki * ctrl->integral;
    ctrl->last_d = -ctrl->kd * ctrl->dq_filt;
    return clampf(ctrl->last_p + ctrl->last_i + ctrl->last_d,
                  -ctrl->out_limit, ctrl->out_limit);

}
