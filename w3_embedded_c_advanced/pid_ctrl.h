#ifndef PID_CTRL_H
#define PID_CTRL_H

#ifdef _WIN32
#define PID_API __declspec(dllexport)
#else
#define PID_API
#endif

typedef struct {
    float kp;
    float ki;
    float kd;
    float dt;        /* 控制周期 (s)，与 MuJoCo timestep=0.002 一致 */
    float i_limit;   /* 积分限幅，防止积分饱和 (Anti-Windup) */
    float out_limit; /* 电机最大力矩限幅 (N*m) */
    float lpf_alpha; /* 速度一阶低通滤波系数 (0 < alpha <= 1, 越小越平滑) */

    /* 内部状态（由 C 控制器维护，Python 只读观测） */
    float integral;
    float dq_filt;
    float last_p;
    float last_i;
    float last_d;
} pid_ctrl_t;

PID_API void  pid_init(pid_ctrl_t *ctrl,
                       float kp, float ki, float kd,
                       float dt, float i_limit, float out_limit,
                       float lpf_alpha);

PID_API float pid_step(pid_ctrl_t *ctrl,
                       float target_rad,
                       float q_meas,
                       float dq_meas);

#endif /* PID_CTRL_H */
