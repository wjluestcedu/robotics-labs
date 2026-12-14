#include "ringbuf.h"

bool ringbuf_init(ringbuf_t *rb, uint8_t *storage, size_t size) {
    /*
     * 校验 1：指针不能为空；
     * 校验 2：至少需要 2 格（留 1 格哨兵后至少能存 1 字节）；
     * 校验 3：(size & (size - 1U)) == 0U 判断 size 是否为 2 的幂：
     *   例如 8 (1000) & 7 (0111) == 0 -> 合法；
     *        6 (0110) & 5 (0101) == 4 -> 非法！
     */
    if (rb == NULL || storage == NULL || size < 2U || (size & (size - 1U)) != 0U) {
        return false;
    }

    rb->buf  = storage;
    rb->mask = size - 1U;
    rb->head = 0U;
    rb->tail = 0U;
    return true;
}

void ringbuf_reset(ringbuf_t *rb) {
    if (rb == NULL) {
        return;
    }
    rb->head = 0U;
    rb->tail = 0U;
}

bool ringbuf_is_empty(const ringbuf_t *rb) {
    if (rb == NULL) {
        return true;
    }
    return (rb->head == rb->tail);
}

bool ringbuf_is_full(const ringbuf_t *rb) {
    if (rb == NULL) {
        return true;
    }
    return (((rb->head + 1U) & rb->mask) == rb->tail);
}

size_t ringbuf_count(const ringbuf_t *rb) {
    if (rb == NULL) {
        return 0U;
    }
    /* 先各快照读 1 次 volatile 索引；无符号减法后与 mask 相与即可直接处理回绕，无需 if 分支 */
    size_t head = rb->head;
    size_t tail = rb->tail;
    return (head - tail) & rb->mask;
}

size_t ringbuf_capacity(const ringbuf_t *rb) {
    if (rb == NULL) {
        return 0U;
    }
    /* 物理空间为 mask + 1，留 1 格哨兵后最大可用字节数正好等于 mask */
    return rb->mask;
}

bool ringbuf_push(ringbuf_t *rb, uint8_t data) {
    if (rb == NULL) {
        return false;
    }
    size_t head = rb->head;
    size_t next_head = (head + 1U) & rb->mask;
    if (next_head == rb->tail) {
        return false;
    }
    rb->buf[head] = data;
    rb->head = next_head;
    return true;
}

bool ringbuf_pop(ringbuf_t *rb, uint8_t *out_data) {
    if (rb == NULL || out_data == NULL) {
        return false;
    }
    size_t tail = rb->tail;
    if (rb->head == tail) {
        return false;
    }
    *out_data = rb->buf[tail];
    rb->tail = (tail + 1U) & rb->mask;
    return true;
}

size_t ringbuf_write(ringbuf_t *rb, const uint8_t *data, size_t len) {
    if (rb == NULL || data == NULL || len == 0U) { 
        return 0U; 
    }
    size_t written = 0U;
    for (size_t i = 0U; i < len; i++) {
        if (!ringbuf_push(rb, data[i])) {
            break; // 缓冲区满，立刻停止并如实汇报已写入的字节数（部分写入）
        }
        written++;
    }       
    return written;
}

size_t ringbuf_read(ringbuf_t *rb, uint8_t *out_data, size_t len) {
    if (rb == NULL || out_data == NULL || len == 0U) {
        return 0U;
    }
    size_t read_cnt = 0U;
    for (size_t i = 0U; i < len; i++) {
        if (!ringbuf_pop(rb, &out_data[i])) {
            break; // 缓冲区读空，立刻停止并如实汇报已读出的字节数
        }
        read_cnt++;
    }
    return read_cnt;
}
