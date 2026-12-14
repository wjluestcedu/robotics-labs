/*
 * W2-Day4 Lab 04: GDB 命令行内存透视抓虫实战 (GDB Bug Hunt)
 *
 * 编译运行 (注意 -O0 禁止优化 + -g 生成调试符号，方便 GDB 逐行查看变量):
 *   gcc -Wall -Wextra -std=c11 -O0 -g 04_gdb_bug_hunt.c -o 04_gdb_bug_hunt.exe
 *   .\04_gdb_bug_hunt.exe
 *
 * GDB 调试入口:
 *   gdb .\04_gdb_bug_hunt.exe
 */

#include <stdint.h>
#include <stdio.h>

#define ADC_BUF_LEN   4
#define SAMPLE_COUNT  4  /* 故意埋的 Bug 1：配置采样次数比数组长度多 1 */

typedef struct {
    uint32_t adc_samples[ADC_BUF_LEN]; /* 4 个 uint32_t，占 16 字节 (+0..+15) */
    uint32_t motor_enable;             /* 紧挨其后 (+16)：安全使能位！0=禁能停机，非0=通电 */
} joint_ctrl_t;

static void sample_adc_task(joint_ctrl_t *ctrl, int count) {
    for (int i = 0; i < count; i++) {
        ctrl->adc_samples[i] = (uint32_t)(1000 + i);
    }
}

static int16_t read_joint_angle_mdeg(const int16_t *angles, int idx) {
    /* 故意埋的 Bug 2：强转成 uint16_t* 手算字节偏移，忘了每个 int16_t 占 2 字节 */
    const uint16_t *raw = (const uint16_t *)angles;
    const int16_t *target = (const int16_t *)(raw + idx);
    return *target;
}

int main(void) {
    printf("================ Bug 1: Silent Struct Overflow ================\n");
    joint_ctrl_t ctrl = {{0U, 0U, 0U, 0U}, 0U};
    printf("Before ADC sample: motor_enable = %u (expected 0 = SAFE)\n",
           (unsigned)ctrl.motor_enable);

    sample_adc_task(&ctrl, SAMPLE_COUNT);

    printf("After  ADC sample: motor_enable = %u\n", (unsigned)ctrl.motor_enable);
    if (ctrl.motor_enable == 0U) {
        printf("[PASS] Bug 1 fixed: motor_enable stayed 0!\n");
    } else {
        printf("[FAIL] DANGER! motor_enable corrupted to %u without touching it!\n",
               (unsigned)ctrl.motor_enable);
    }

    printf("\n================ Bug 2: Little-Endian Pointer Stride ================\n");
    const int16_t joint_angles[4] = {1000, 2000, 3000, 4000};
    int16_t angle1 = read_joint_angle_mdeg(joint_angles, 1);

    printf("joint_angles[1] read via pointer = %d mdeg (expected 2000 mdeg)\n",
           (int)angle1);
    if (angle1 == 2000) {
        printf("[PASS] Bug 2 fixed: joint_angles[1] == 2000 mdeg!\n");
    } else {
        printf("[FAIL] Misaligned Little-Endian read! Got %d instead of 2000\n",
               (int)angle1);
    }

    return 0;
}
