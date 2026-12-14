/*
 * W2-Day3 Lab 03: 环形缓冲区全边界单元测试与万次回绕压测 (<assert.h>)
 *
 * 多文件编译运行 (在 robotics-labs\w2_embedded_c 目录下):
 *   gcc -Wall -Wextra -std=c11 -g ringbuf.c 03_ringbuf_test.c -o 03_ringbuf_test.exe
 *   .\03_ringbuf_test.exe
 */

#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "ringbuf.h"

/* 测试 1：空指针防呆 & 非法容量初始化拦截 */
static void test_null_and_invalid_init(void) {
    uint8_t storage[16] = {0};
    ringbuf_t rb;
    uint8_t dummy = 0U;

    /* 非法指针与非 2 的幂容量必须返回 false */
    assert(!ringbuf_init(NULL, storage, 8U));
    assert(!ringbuf_init(&rb, NULL, 8U));

    const size_t bad_sizes[] = {0U, 1U, 3U, 6U, 15U};
    for (size_t i = 0U; i < sizeof(bad_sizes) / sizeof(bad_sizes[0]); i++) {
        assert(!ringbuf_init(&rb, storage, bad_sizes[i]));
    }

    /* 所有函数传 NULL 均不得崩溃，且返回安全默认值 */
    ringbuf_reset(NULL);
    assert(ringbuf_is_empty(NULL) == true);
    assert(ringbuf_is_full(NULL) == true);
    assert(ringbuf_count(NULL) == 0U);
    assert(ringbuf_capacity(NULL) == 0U);
    assert(ringbuf_push(NULL, 0x55U) == false);
    assert(ringbuf_pop(NULL, &dummy) == false);

    assert(ringbuf_init(&rb, storage, 8U) == true);
    assert(ringbuf_pop(&rb, NULL) == false);
    assert(ringbuf_write(NULL, storage, 4U) == 0U);
    assert(ringbuf_read(NULL, storage, 4U) == 0U);

    printf("[PASS] Test 1: NULL pointer guards & invalid size init\n");
}

/* 测试 2：极限最小缓冲区 size = 2（留 1 格哨兵后仅能存 1 字节） */
static void test_min_capacity_size_2(void) {
    uint8_t mem[2] = {0};
    ringbuf_t rb;
    assert(ringbuf_init(&rb, mem, 2U) == true);
    assert(ringbuf_capacity(&rb) == 1U);
    assert(rb.mask == 1U);

    /* 连续 10 轮：每次都触发 0 -> 1 -> 0 极小回绕 */
    for (uint8_t round = 0U; round < 10U; round++) {
        uint8_t val = (uint8_t)(0x10U + round);
        uint8_t out = 0U;

        assert(ringbuf_is_empty(&rb));
        assert(ringbuf_push(&rb, val) == true);
        assert(ringbuf_is_full(&rb));
        assert(ringbuf_count(&rb) == 1U);

        /* 此时已满，第 2 次 push 必须拒绝 */
        assert(ringbuf_push(&rb, 0xFFU) == false);

        assert(ringbuf_pop(&rb, &out) == true);
        assert(out == val);
        assert(ringbuf_is_empty(&rb));
        assert(ringbuf_count(&rb) == 0U);
    }

    printf("[PASS] Test 2: Minimal size=2 buffer (10 wrap-around rounds)\n");
}

/* 测试 3：reset 重置后复用 */
static void test_reset_and_reuse(void) {
    uint8_t mem[8] = {0};
    ringbuf_t rb;
    assert(ringbuf_init(&rb, mem, 8U) == true);

    for (uint8_t i = 0U; i < 5U; i++) {
        assert(ringbuf_push(&rb, i) == true);
    }
    assert(ringbuf_count(&rb) == 5U);

    ringbuf_reset(&rb);
    assert(ringbuf_is_empty(&rb) == true);
    assert(ringbuf_is_full(&rb) == false);
    assert(ringbuf_count(&rb) == 0U);

    uint8_t out = 0U;
    assert(ringbuf_push(&rb, 0x5AU) == true);
    assert(ringbuf_pop(&rb, &out) == true);
    assert(out == 0x5AU);
    assert(ringbuf_is_empty(&rb) == true);

    printf("[PASS] Test 3: ringbuf_reset & clean reuse\n");
}

/* 测试 4：批量读写与“部分写入/部分读出” */
static void test_batch_write_read_partial(void) {
    uint8_t mem[8] = {0};
    ringbuf_t rb;
    assert(ringbuf_init(&rb, mem, 8U) == true); /* 可用容量 7 字节 */

    uint8_t tmp[4] = {0};
    assert(ringbuf_write(&rb, NULL, 4U) == 0U);
    assert(ringbuf_write(&rb, tmp, 0U) == 0U);
    assert(ringbuf_read(&rb, NULL, 4U) == 0U);
    assert(ringbuf_read(&rb, tmp, 0U) == 0U);

    const uint8_t chunk1[5] = {1U, 2U, 3U, 4U, 5U};
    assert(ringbuf_write(&rb, chunk1, 5U) == 5U);
    assert(ringbuf_count(&rb) == 5U);

    /* 当前仅剩 2 格空位，尝试写入 5 字节必须“部分写入”返回 2 */
    const uint8_t chunk2[5] = {6U, 7U, 8U, 9U, 10U};
    assert(ringbuf_write(&rb, chunk2, 5U) == 2U);
    assert(ringbuf_count(&rb) == 7U);
    assert(ringbuf_is_full(&rb) == true);

    /* 先读 4 字节，检查 FIFO 顺序 {1, 2, 3, 4} */
    uint8_t rx[10] = {0};
    assert(ringbuf_read(&rb, rx, 4U) == 4U);
    const uint8_t exp1[4] = {1U, 2U, 3U, 4U};
    assert(memcmp(rx, exp1, sizeof(exp1)) == 0);
    assert(ringbuf_count(&rb) == 3U);

    /* 当前仅剩 3 字节，尝试读 10 字节必须“部分读出”返回 3，且等于 {5, 6, 7} */
    assert(ringbuf_read(&rb, rx, 10U) == 3U);
    const uint8_t exp2[3] = {5U, 6U, 7U};
    assert(memcmp(rx, exp2, sizeof(exp2)) == 0);
    assert(ringbuf_is_empty(&rb) == true);

    printf("[PASS] Test 4: Batch write/read & partial transfer\n");
}

/* 测试 5：10000 字节变长块跨边界高频回绕压力测试 */
static void test_10000_wraparound_stress(void) {
    uint8_t mem[16] = {0};
    ringbuf_t rb;
    assert(ringbuf_init(&rb, mem, 16U) == true); /* 可用容量 15 字节 */

    const size_t total_bytes = 10000U;
    size_t tx_seq = 0U;
    size_t rx_seq = 0U;
    size_t round  = 0U;

    while (rx_seq < total_bytes) {
        size_t written = 0U;
        if (tx_seq < total_bytes) {
            /* 每次生成 1~7 字节变长块写入，强迫 head 不断跨越 15->0 边界 */
            size_t want_w = (round % 7U) + 1U;
            if (want_w > total_bytes - tx_seq) {
                want_w = total_bytes - tx_seq;
            }
            uint8_t tx_buf[7] = {0};
            for (size_t i = 0U; i < want_w; i++) {
                tx_buf[i] = (uint8_t)((tx_seq + i) & 0xFFU);
            }
            written = ringbuf_write(&rb, tx_buf, want_w);
            tx_seq += written;
        }

        /* 每次尝试读取 1~5 字节（与写入节奏错开），强迫 tail 异步追赶并频繁回绕 */
        size_t want_r = (round % 5U) + 1U;
        uint8_t rx_buf[5] = {0};
        size_t got = ringbuf_read(&rb, rx_buf, want_r);

        assert(written > 0U || got > 0U);

        for (size_t i = 0U; i < got; i++) {
            assert(rx_buf[i] == (uint8_t)(rx_seq & 0xFFU));
            rx_seq++;
        }

        assert(ringbuf_count(&rb) == (tx_seq - rx_seq));
        round++;
    }

    assert(tx_seq == total_bytes);
    assert(rx_seq == total_bytes);
    assert(ringbuf_is_empty(&rb) == true);

    printf("[PASS] Test 5: 10000-byte variable-chunk wrap-around stress (%u rounds)\n",
           (unsigned)round);
}

int main(void) {
    printf("================ Ring Buffer Day-3 Unit Test Suite ================\n");
    test_null_and_invalid_init();
    test_min_capacity_size_2();
    test_reset_and_reuse();
    test_batch_write_read_partial();
    test_10000_wraparound_stress();
    printf("===================================================================\n");
    printf("ALL 5 UNIT TEST SUITES PASSED! (10000-byte wrap-around verified)\n");
    return 0;
}
