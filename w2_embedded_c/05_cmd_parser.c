/*
 * W2-Day5 Lab 05: Ring Buffer + 嵌入式串口命令解析器 (UART Command Parser)
 *
 * 多文件编译运行 (复用你写的 ringbuf.c):
 *   gcc -Wall -Wextra -std=c11 -g ringbuf.c 05_cmd_parser.c -o 05_cmd_parser.exe
 *   .\05_cmd_parser.exe
 */

#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "ringbuf.h"

typedef struct {
    uint8_t led_on; /* 0 = OFF, 1 = ON */
    int32_t kp;     /* 位置环比例增益 */
    int32_t kd;     /* 速度/阻尼微分增益 */
} robot_cfg_t;

/* 解析单行已剥离换行的完整命令（注意 C 字符串不能用 ==，必须用 strcmp） */
static bool parse_command(const char *cmd, robot_cfg_t *cfg) {
    if (cmd == NULL || cfg == NULL) {
        return false;
    }

    if (strcmp(cmd, "led on") == 0) {
        cfg->led_on = 1U;
        return true;
    }

    if (strcmp(cmd, "led off") == 0) {
        cfg->led_on = 0U;
        return true;
    }

        int val = 0;
        if (sscanf(cmd, "set kp %d", &val) == 1) {
             cfg->kp = (int32_t)val;
             return true;
        }

        int val_kd = 0;
        if (sscanf(cmd, "set kd %d", &val_kd) == 1) {
             cfg->kd = (int32_t)val_kd;
             return true;
        }
    return false; /* 无法识别的非法命令 */
}

/* 模拟 STM32 串口接收中断（ISR）：把刚到引脚的一段字节流直接灌进 Ring Buffer */
static void uart_isr_receive_chunk(ringbuf_t *rb, const char *chunk) {
    size_t len = strlen(chunk);
    size_t written = ringbuf_write(rb, (const uint8_t *)chunk, len);
    assert(written == len);
}

/* 模拟主循环轮询：从 Ring Buffer 逐字节捞数据拼成一整行，遇到 '\n' 再交给 parse_command */
static void uart_main_poll(ringbuf_t *rb, robot_cfg_t *cfg, int *ok_cnt, int *err_cnt) {
    /*
     * static 局部变量（重要！）：
     * 存在静态区而非栈区，函数退出后内容不丢失！
     * 这样哪怕某次串口中断只收到半截命令 "set "，下次中断再收到 "kp 120\n" 时也能无缝拼上！
     */
    static char   line_buf[32];
    static size_t line_len = 0U;

    uint8_t ch = 0U;
    while (ringbuf_pop(rb, &ch)) {
        if (ch == '\r') {
            continue; /* 忽略 Windows 风格的回车符 '\r' */
        }

        if (ch == '\n') {
            if (line_len > 0U) {
                line_buf[line_len] = '\0'; /* 末尾必须补 0x00 ('\0') 才是合法 C 字符串！ */
                if (parse_command(line_buf, cfg)) {
                    (*ok_cnt)++;
                    printf("[CMD OK ] \"%s\" -> led=%u, kp=%d, kd=%d\n",
                           line_buf, (unsigned)cfg->led_on, (int)cfg->kp, (int)cfg->kd);
                } else {
                    (*err_cnt)++;
                    printf("[CMD ERR] unknown/invalid: \"%s\"\n", line_buf);
                }
                line_len = 0U;
            }
        } else {
            /* 留出最后 1 字节放 '\0'，防止超长命令把栈/静态区写穿 */
            if (line_len < sizeof(line_buf) - 1U) {
                line_buf[line_len] = (char)ch;
                line_len++;
            }
        }
    }
}

int main(void) {
    uint8_t uart_mem[64] = {0};
    ringbuf_t uart_rb;
    assert(ringbuf_init(&uart_rb, uart_mem, 64U) == true);

    robot_cfg_t cfg = {0U, 50, 5};
    int ok_cnt  = 0;
    int err_cnt = 0;

    printf("================ W2-Day5: UART Command Parser ================\n");
    printf("Initial config: led=%u, kp=%d, kd=%d\n\n",
           (unsigned)cfg.led_on, (int)cfg.kp, (int)cfg.kd);

    /* 第 1 帧突发：含 1 条完整命令 "led on\r\n" + 半截命令 "set " */
    printf("--- Poll 1: ISR receives \"led on\\r\\nset \" ---\n");
    uart_isr_receive_chunk(&uart_rb, "led on\r\nset ");
    uart_main_poll(&uart_rb, &cfg, &ok_cnt, &err_cnt);
    assert(cfg.led_on == 1U);

    /* 第 2 帧突发：把前半截接上 "kp 120\n"，再紧跟 "set kd 15\n" */
    printf("\n--- Poll 2: ISR receives \"kp 120\\nset kd 15\\n\" ---\n");
    uart_isr_receive_chunk(&uart_rb, "kp 120\nset kd 15\n");
    uart_main_poll(&uart_rb, &cfg, &ok_cnt, &err_cnt);
    assert(cfg.kp == 120);
    assert(cfg.kd == 15);

    /* 第 3 帧突发：混入两条非法命令 "bad_cmd" / "set kp abc"（不能改坏原参数）+ "led off" */
    printf("\n--- Poll 3: ISR receives invalid cmds + \"led off\\n\" ---\n");
    uart_isr_receive_chunk(&uart_rb, "bad_cmd\nset kp abc\nled off\n");
    uart_main_poll(&uart_rb, &cfg, &ok_cnt, &err_cnt);

    assert(cfg.led_on == 0U);
    assert(cfg.kp == 120);
    assert(cfg.kd == 15);
    assert(ok_cnt == 4);
    assert(err_cnt == 2);

    printf("\n==============================================================\n");
    printf("[PASS] ALL UART COMMAND PARSER TESTS PASSED! (W2 Complete!)\n");
    return 0;
}
