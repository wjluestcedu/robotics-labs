#ifndef RINGBUF_H
#define RINGBUF_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/*
 * 嵌入式环形缓冲区 (Single-Producer Single-Consumer FIFO)
 * 硬件约束：
 *   1. 静态内存：由外部传入 storage 数组，严禁 malloc/free；
 *   2. 容量限制：size 必须为 2 的幂（如 8/64/256），用 & mask 零除法回绕；
 *   3. 写满策略：留 1 格哨兵区分满/空（可用容量 = size - 1），满时拒绝新数据 (Drop Newest)；
 *   4. 中断并发：面向单 ISR 写 + 单主循环读，head/tail 加 volatile 防止编译器缓存优化。
 */
typedef struct {
    uint8_t        *buf;   /* 指向调用方提供的静态数组（禁止 malloc） */
    size_t          mask;  /* size - 1，用于单周期位运算 & mask 回绕 */
    volatile size_t head;  /* 写下标：仅生产者（ISR）修改，必须 volatile */
    volatile size_t tail;  /* 读下标：仅消费者（Main）修改，必须 volatile */
} ringbuf_t;

bool   ringbuf_init(ringbuf_t *rb, uint8_t *storage, size_t size);
void   ringbuf_reset(ringbuf_t *rb);
bool   ringbuf_is_empty(const ringbuf_t *rb);
bool   ringbuf_is_full(const ringbuf_t *rb);
size_t ringbuf_count(const ringbuf_t *rb);
size_t ringbuf_capacity(const ringbuf_t *rb);

bool   ringbuf_push(ringbuf_t *rb, uint8_t data);
bool   ringbuf_pop(ringbuf_t *rb, uint8_t *out_data);
size_t ringbuf_write(ringbuf_t *rb, const uint8_t *data, size_t len);
size_t ringbuf_read(ringbuf_t *rb, uint8_t *out_data, size_t len);

#endif /* RINGBUF_H */
