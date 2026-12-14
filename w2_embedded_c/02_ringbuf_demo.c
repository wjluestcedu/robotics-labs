/*
 * W2-Day2 Lab 02: 环形缓冲区 (Ring Buffer) 冒烟测试
 *
 * 多文件编译运行 (在 robotics-labs\w2_embedded_c 目录下):
 *   gcc -Wall -Wextra -std=c11 -g ringbuf.c 02_ringbuf_demo.c -o 02_ringbuf_demo.exe
 *   .\02_ringbuf_demo.exe
 */

#include <stdint.h>
#include <stdio.h>
#include "ringbuf.h"

int main(void) {
    int failures = 0;

    printf("================ Test 1: Init Validation ================\n");
    uint8_t bad_buf[6] = {0};
    uint8_t rx_storage[8] = {0};
    ringbuf_t rb;

    bool init_bad = ringbuf_init(&rb, bad_buf, 6U);
    bool init_ok  = ringbuf_init(&rb, rx_storage, 8U);
    size_t cap    = ringbuf_capacity(&rb);

    if (!init_bad && init_ok && cap == 7U && ringbuf_is_empty(&rb)) {
        printf("[PASS] bad size(6) rejected, size(8) accepted -> usable capacity = %u B\n",
               (unsigned)cap);
    } else {
        printf("[FAIL] init_bad=%d, init_ok=%d, cap=%u\n",
               (int)init_bad, (int)init_ok, (unsigned)cap);
        failures++;
    }

    printf("\n================ Test 2: Push to Full & Drop Newest ================\n");
    bool push_all_ok = true;
    for (uint8_t i = 0U; i < 7U; i++) {
        uint8_t val = (uint8_t)(0xA1U + i);
        if (!ringbuf_push(&rb, val)) {
            push_all_ok = false;
        }
    }
    bool push_8th = ringbuf_push(&rb, 0xA8U); /* 第 8 字节必须被拒绝（留 1 格哨兵） */

    if (push_all_ok && !push_8th && ringbuf_is_full(&rb) && ringbuf_count(&rb) == 7U) {
        printf("[PASS] pushed 0xA1..0xA7 (count=%u, is_full=1), 8th byte 0xA8 dropped!\n",
               (unsigned)ringbuf_count(&rb));
    } else {
        printf("[FAIL] push_all_ok=%d, push_8th=%d, is_full=%d, count=%u\n",
               (int)push_all_ok, (int)push_8th, (int)ringbuf_is_full(&rb),
               (unsigned)ringbuf_count(&rb));
        failures++;
    }

    printf("\n================ Test 3: Pop 3 Bytes via Output Pointer ================\n");
    uint8_t popped[3] = {0};
    bool pop_ok = true;
    for (int i = 0; i < 3; i++) {
        if (!ringbuf_pop(&rb, &popped[i])) {
            pop_ok = false;
        }
    }
    bool match_3 = (popped[0] == 0xA1U && popped[1] == 0xA2U && popped[2] == 0xA3U);

    if (pop_ok && match_3 && ringbuf_count(&rb) == 4U && !ringbuf_is_full(&rb)) {
        printf("[PASS] popped 0x%02X 0x%02X 0x%02X -> remaining count=%u (head=%u, tail=%u)\n",
               (unsigned)popped[0], (unsigned)popped[1], (unsigned)popped[2],
               (unsigned)ringbuf_count(&rb), (unsigned)rb.head, (unsigned)rb.tail);
    } else {
        printf("[FAIL] pop_ok=%d, got=0x%02X 0x%02X 0x%02X, count=%u\n",
               (int)pop_ok, (unsigned)popped[0], (unsigned)popped[1], (unsigned)popped[2],
               (unsigned)ringbuf_count(&rb));
        failures++;
    }

    printf("\n================ Test 4: Wrap-around (7 -> 0) & Drain ================\n");
    bool push_wrap = ringbuf_push(&rb, 0xB1U)
                  && ringbuf_push(&rb, 0xB2U)
                  && ringbuf_push(&rb, 0xB3U);

    const uint8_t expected[7] = {0xA4U, 0xA5U, 0xA6U, 0xA7U, 0xB1U, 0xB2U, 0xB3U};
    uint8_t actual[7] = {0};
    bool drain_ok = true;
    bool seq_ok   = true;

    for (int i = 0; i < 7; i++) {
        if (!ringbuf_pop(&rb, &actual[i])) {
            drain_ok = false;
        } else if (actual[i] != expected[i]) {
            seq_ok = false;
        }
    }
    uint8_t dummy = 0U;
    bool extra_pop = ringbuf_pop(&rb, &dummy);

    if (push_wrap && drain_ok && seq_ok && ringbuf_is_empty(&rb) && !extra_pop) {
        printf("[PASS] wrapped head=7->0->2, drained 7 bytes in exact FIFO order!\n");
    } else {
        printf("[FAIL] push_wrap=%d, drain_ok=%d, seq_ok=%d, empty=%d, extra_pop=%d\n",
               (int)push_wrap, (int)drain_ok, (int)seq_ok,
               (int)ringbuf_is_empty(&rb), (int)extra_pop);
        failures++;
    }

    printf("\n================ Summary ================\n");
    if (failures == 0) {
        printf("ALL 4 TESTS PASSED! (Ring Buffer is ready for Day 3 stress tests!)\n");
        return 0;
    } else {
        printf("%d TEST(S) FAILED.\n", failures);
        return 1;
    }
}
