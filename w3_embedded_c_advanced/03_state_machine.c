/*
 * W3-Day3 Lab 03: 函数指针与表驱动状态机 (机器人关节 FOC 驱动器与故障锁存保护)
 *
 * 编译运行 (在 robotics-labs\w3_embedded_c_advanced 目录下):
 *   gcc -Wall -Wextra -std=c11 -g 03_state_machine.c -o 03_state_machine.exe
 *   .\03_state_machine.exe
 */

#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

/* ==================== 1. 状态与事件枚举（矩阵行列索引） ==================== */
typedef enum {
    STATE_IDLE = 0, /* 待机：PWM 关闭，等待校准或使能 */
    STATE_CALIB,    /* 校准中：正在测量编码器电角度零位 */
    STATE_RUN,      /* 闭环运行：逆变桥 PWM 使能，接收力矩指令 */
    STATE_FAULT,    /* 故障锁存：紧急关断 PWM，必须显式清故障后才能恢复 */
    STATE_COUNT
} joint_state_t;

typedef enum {
    EVT_CALIB_START = 0, /* 请求开始编码器零位校准 */
    EVT_CALIB_DONE,      /* 校准流程完成 */
    EVT_ENABLE,          /* 上层请求使能电机（arg = 目标力矩 mN·m） */
    EVT_DISABLE,         /* 上层请求失能电机 */
    EVT_FAULT,           /* 触发硬件/通信故障（arg = 故障码，如 0x01 过流 / 0x02 CAN超时） */
    EVT_CLEAR_FAULT,     /* 显式清除故障锁存 */
    EVT_COUNT
} joint_event_t;

const char *const STATE_NAMES[STATE_COUNT] = {
    "IDLE",
    "CALIB",
    "RUN",
    "FAULT",
};

const char *const EVT_NAMES[EVT_COUNT] = {
    "CALIB_START",
    "CALIB_DONE",
    "ENABLE",
    "DISABLE",
    "FAULT",
    "CLEAR_FAULT",
};

/* ==================== 2. 关节控制上下文与函数指针类型 ==================== */
typedef struct {
    joint_state_t state;
    bool          calibrated;      /* 编码器电角度零位是否已完成校准 */
    bool          pwm_enabled;     /* 逆变桥 PWM 输出使能标志 */
    int32_t       torque_cmd_mNm;  /* 当前目标力矩指令 (mN·m) */
    uint32_t      fault_count;     /* 累计故障次数 */
    uint32_t      last_fault_code; /* 最近一次故障码 (0=无故障, 0x01=过流, 0x02=CAN超时) */
} joint_ctx_t;

/* 状态动作函数指针：输入上下文与事件参数，执行动作并返回迁移后的下一状态 */
typedef joint_state_t (*fsm_handler_fn)(joint_ctx_t *ctx, uint32_t arg);

/* ==================== 3. 状态动作处理函数 (Action Handlers) ==================== */
joint_state_t on_calib_start(joint_ctx_t *ctx, uint32_t arg) {
    (void)arg;
    ctx->pwm_enabled    = false;
    ctx->torque_cmd_mNm = 0;
    printf("  [ACT] Start encoder zero-offset calibration...\n");
    return STATE_CALIB;
}

joint_state_t on_calib_done(joint_ctx_t *ctx, uint32_t arg) {
    (void)arg;
    ctx->calibrated = true;
    printf("  [ACT] Calibration done! calibrated=true\n");
    return STATE_IDLE;
}

joint_state_t on_enable(joint_ctx_t *ctx, uint32_t arg) {
    /*
     * TODO 1：实现安全守卫条件 (Guard Condition) 与使能动作：
     *   背景：FOC 电机未完成编码器电角度零位校准前绝对不能强行上电闭环（会飞车/过流）！
     *   请删掉下面 3 行占位代码，补全逻辑：
     *     if (!ctx->calibrated) {
     *         printf("  [GUARD] Refuse ENABLE: encoder not calibrated!\n");
     *         return STATE_IDLE;
     *     }
     *     ctx->pwm_enabled    = true;
     *     ctx->torque_cmd_mNm = (int32_t)arg;
     *     printf("  [ACT] Motor enabled! PWM ON, torque_cmd=%d mN*m\n", ctx->torque_cmd_mNm);
     *     return STATE_RUN;
     */
    if (!ctx->calibrated) {
        printf("  [GUARD] Refuse ENABLE: encoder not calibrated!\n");
        return STATE_IDLE;
    }
    ctx->pwm_enabled    = true;
    ctx->torque_cmd_mNm = (int32_t)arg;
    printf("  [ACT] Motor enabled! PWM ON, torque_cmd=%d mN*m\n", ctx->torque_cmd_mNm);
    return STATE_RUN;
}

joint_state_t on_disable(joint_ctx_t *ctx, uint32_t arg) {
    (void)arg;
    ctx->pwm_enabled    = false;
    ctx->torque_cmd_mNm = 0;
    printf("  [ACT] Motor disabled safely (PWM OFF, torque=0)\n");
    return STATE_IDLE;
}

joint_state_t on_fault(joint_ctx_t *ctx, uint32_t arg) {
    ctx->pwm_enabled     = false;
    ctx->torque_cmd_mNm  = 0;
    ctx->fault_count++;
    ctx->last_fault_code = arg;
    printf("  [ACT] !!! FAULT 0x%02X -> Emergency PWM OFF & latch FAULT !!!\n", (unsigned)arg);
    return STATE_FAULT;
}

joint_state_t on_clear_fault(joint_ctx_t *ctx, uint32_t arg) {
    (void)arg;
    ctx->last_fault_code = 0U;
    printf("  [ACT] Fault cleared -> back to safe IDLE (must re-enable)\n");
    return STATE_IDLE;
}

/* ==================== 4. 二维函数指针状态转移表 (ROM / Flash) ==================== */
/*
 * 使用 const 修饰，在 STM32 上整张表直接存进 Flash (ROM)，零 SRAM 占用；
 * 未显式指定的单元格自动初始化为 NULL，代表“当前状态下禁止该事件”（自动忽略）。
 */
static const fsm_handler_fn g_fsm_table[STATE_COUNT][EVT_COUNT] = {
    [STATE_IDLE] = {
        [EVT_CALIB_START] = on_calib_start,
        [EVT_ENABLE]      = on_enable,
        [EVT_FAULT]       = on_fault,
    },
    [STATE_CALIB] = {
        [EVT_CALIB_DONE]  = on_calib_done,
        [EVT_FAULT]       = on_fault,
    },
    /*
     * TODO 2A：补全 STATE_RUN（闭环运行态）允许响应的两个事件：
     *   [STATE_RUN] = {
     *       [EVT_DISABLE] = on_disable,
     *       [EVT_FAULT]   = on_fault,
     *   },
     */
    [STATE_RUN] = { 
        [EVT_DISABLE] = on_disable,
        [EVT_FAULT]   = on_fault,
    },

    /*
     * TODO 2B：补全 STATE_FAULT（故障锁存态）唯一允许的恢复事件：
     *   注意：故障态下不能直接 EVT_ENABLE，必须先 EVT_CLEAR_FAULT 退回 IDLE！
     *   [STATE_FAULT] = {
     *       [EVT_CLEAR_FAULT] = on_clear_fault,
     *   },
     */
    [STATE_FAULT] = {
        [EVT_CLEAR_FAULT] = on_clear_fault,
    },
};

/* ==================== 5. 状态机 O(1) 查表调度器 ==================== */
static bool fsm_dispatch(joint_ctx_t *ctx, joint_event_t evt, uint32_t arg) {
    /*
     * TODO 3：实现 O(1) 查表调度器（4 步）：
     *   1. 防御性边界检查：
     *      if (ctx == NULL || ctx->state >= STATE_COUNT || evt >= EVT_COUNT) { return false; }
     *   2. 从二维函数指针表取出处理函数：
     *      fsm_handler_fn handler = g_fsm_table[ctx->state][evt];
     *   3. 若 handler == NULL（非法事件/当前状态不支持）：
     *      printf("[FSM] %s --(%s)--> [IGNORED]\n", STATE_NAMES[ctx->state], EVT_NAMES[evt]);
     *      return false;
     *   4. 调用函数指针更新状态并打印日志：
     *      joint_state_t prev = ctx->state;
     *      joint_state_t next = handler(ctx, arg);
     *      ctx->state = next;
     *      printf("[FSM] %s --(%s)--> %s\n", STATE_NAMES[prev], EVT_NAMES[evt], STATE_NAMES[next]);
     *      return true;
     */
    if (ctx == NULL || ctx->state >= STATE_COUNT || evt >= EVT_COUNT) { return false; }
    fsm_handler_fn handler = g_fsm_table[ctx->state][evt];
    if (handler == NULL) {
        printf("[FSM] %s --(%s)--> [IGNORED]\n", STATE_NAMES[ctx->state], EVT_NAMES[evt]);
        return false;
    }
    joint_state_t prev = ctx->state;
    joint_state_t next = handler(ctx, arg);
    ctx->state = next;
    printf("[FSM] %s --(%s)--> %s\n", STATE_NAMES[prev], EVT_NAMES[evt], STATE_NAMES[next]);
    return true;
}

/* ==================== 6. 自检测试用例 (5 大工业级场景) ==================== */
int main(void) {
    printf("================ FSM Table Footprint (STM32 Flash) ================\n");
    printf("g_fsm_table: %u x %u matrix, sizeof = %u bytes\n",
           (unsigned)STATE_COUNT,
           (unsigned)EVT_COUNT,
           (unsigned)sizeof(g_fsm_table));

    joint_ctx_t ctx = {
        .state           = STATE_IDLE,
        .calibrated      = false,
        .pwm_enabled     = false,
        .torque_cmd_mNm  = 0,
        .fault_count     = 0U,
        .last_fault_code = 0U,
    };

    printf("\n================ Test 1: Guard Rejects Uncalibrated ENABLE ================\n");
    bool handled = fsm_dispatch(&ctx, EVT_ENABLE, 1000U);
    assert(handled == true);
    assert(ctx.state == STATE_IDLE);
    assert(ctx.pwm_enabled == false);
    assert(ctx.torque_cmd_mNm == 0);
    printf("[PASS] Guard blocked uncalibrated ENABLE!\n");

    printf("\n================ Test 2: Calibrate -> Enable Closed-Loop ================\n");
    assert(fsm_dispatch(&ctx, EVT_CALIB_START, 0U) == true);
    assert(ctx.state == STATE_CALIB);
    assert(fsm_dispatch(&ctx, EVT_CALIB_DONE, 0U) == true);
    assert(ctx.state == STATE_IDLE);
    assert(ctx.calibrated == true);

    assert(fsm_dispatch(&ctx, EVT_ENABLE, 1500U) == true);
    assert(ctx.state == STATE_RUN);
    assert(ctx.pwm_enabled == true);
    assert(ctx.torque_cmd_mNm == 1500);
    printf("[PASS] Calibration -> Enable -> STATE_RUN verified!\n");

    printf("\n================ Test 3: Ignore Illegal Events in STATE_RUN ================\n");
    assert(fsm_dispatch(&ctx, EVT_CALIB_START, 0U) == false);
    assert(fsm_dispatch(&ctx, EVT_CLEAR_FAULT, 0U) == false);
    assert(ctx.state == STATE_RUN);
    assert(ctx.torque_cmd_mNm == 1500);
    printf("[PASS] Illegal events in STATE_RUN safely ignored!\n");

    printf("\n================ Test 4: Emergency Fault & Fault Latch ================\n");
    assert(fsm_dispatch(&ctx, EVT_FAULT, 0x02U) == true);
    assert(ctx.state == STATE_FAULT);
    assert(ctx.pwm_enabled == false);
    assert(ctx.torque_cmd_mNm == 0);
    assert(ctx.fault_count == 1U);
    assert(ctx.last_fault_code == 0x02U);

    /* 故障锁存验证：未清除故障前，直接下发 ENABLE 必须被表驱动拦截 */
    assert(fsm_dispatch(&ctx, EVT_ENABLE, 1000U) == false);
    assert(ctx.state == STATE_FAULT);
    assert(ctx.pwm_enabled == false);
    printf("[PASS] Fault cutoff & fault-latch protection verified!\n");

    printf("\n================ Test 5: Clear Fault -> Re-Enable -> Safe Disable ================\n");
    assert(fsm_dispatch(&ctx, EVT_CLEAR_FAULT, 0U) == true);
    assert(ctx.state == STATE_IDLE);
    assert(ctx.last_fault_code == 0U);

    assert(fsm_dispatch(&ctx, EVT_ENABLE, 800U) == true);
    assert(ctx.state == STATE_RUN);
    assert(ctx.pwm_enabled == true);
    assert(ctx.torque_cmd_mNm == 800);

    assert(fsm_dispatch(&ctx, EVT_DISABLE, 0U) == true);
    assert(ctx.state == STATE_IDLE);
    assert(ctx.pwm_enabled == false);
    assert(ctx.torque_cmd_mNm == 0);
    printf("[PASS] Recovery -> Re-enable -> Disable verified!\n");

    printf("\n=====================================================================\n");
    printf("ALL TABLE-DRIVEN FSM TESTS PASSED!\n");
    return 0;
}
