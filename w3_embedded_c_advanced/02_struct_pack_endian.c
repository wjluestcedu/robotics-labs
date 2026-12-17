/*
 * W3-Day2 Lab 02: 结构体字节对齐、#pragma pack(1) 与 CAN 报文大小端打包拆包
 *
 * 编译运行 (在 robotics-labs\w3_embedded_c_advanced 目录下):
 *   gcc -Wall -Wextra -std=c11 -g 02_struct_pack_endian.c -o 02_struct_pack_endian.exe
 *   .\02_struct_pack_endian.exe
 */

#include <assert.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

/* 1. 默认结构体对齐：1B + (3B空洞) + 4B + 2B + (2B尾空洞) = 12 字节！ */
typedef struct {
    uint8_t  cmd_id;       /* offset 0 */
    uint32_t timestamp_us; /* offset 4 (前面被编译器偷偷插了 3 字节 Padding!) */
    uint16_t torque_mNm;   /* offset 8 (末尾再补 2 字节凑齐 4 的倍数) */
} can_padded_t;

/* 2. 强制 1 字节紧凑打包：零空洞，严格占 1 + 4 + 2 = 7 字节 */
#pragma pack(push, 1)
typedef struct {
    uint8_t  cmd_id;       /* offset 0 */
    uint32_t timestamp_us; /* offset 1 */
    uint16_t torque_mNm;   /* offset 5 */
} can_packed_t;
#pragma pack(pop)

/* 3. 按成员从大到小重排（不加 pack 也能省空间，且保持自然对齐！）：4 + 2 + 1 + (1B空洞) = 8 字节 */
typedef struct {
    uint32_t timestamp_us; /* offset 0 */
    uint16_t torque_mNm;   /* offset 4 */
    uint8_t  cmd_id;       /* offset 6 (+1B 尾空洞) */
} can_reordered_t;

static void print_hex_bytes(const char *label, const uint8_t *buf, size_t len) {
    printf("%-20s:", label);
    for (size_t i = 0U; i < len; i++) {
        printf(" %02X", (unsigned)buf[i]);
    }
    printf("\n");
}

static uint16_t bswap16(uint16_t v) {
    return (uint16_t)((v >> 8U) | (v << 8U));
}

static uint32_t bswap32(uint32_t v) {
    /*
     * TODO 1：把 32 位小端整数翻转成大端（例如 0x12345678 -> 0x78563412）
     * 请删掉下面两行占位代码，改用“掩码 + 移位”返回交换后的 32 位值：
     *   return ((v & 0x000000FFU) << 24U)
     *        | ((v & 0x0000FF00U) <<  8U)
     *        | ((v & 0x00FF0000U) >>  8U)
     *        | ((v & 0xFF000000U) >> 24U);
     */
        return ((v & 0x000000FFU) << 24U)
             | ((v & 0x0000FF00U) <<  8U)
             | ((v & 0x00FF0000U) >>  8U)
             | ((v & 0xFF000000U) >> 24U);   
}

/*
 * 工业级最稳打包写法（不依赖编译器 #pragma pack，完全免疫对齐空洞与 CPU 大小端差异）：
 * 将关节指令按 Motorola (大端，高字节在前) 装入 8 字节 CAN 帧：
 *   Byte[0]    : joint_id
 *   Byte[1..2] : pos_mdeg      (16-bit Big-Endian)
 *   Byte[3..6] : timestamp_us  (32-bit Big-Endian)
 *   Byte[7]    : Byte[0..6] 逐字节异或校验和 (XOR Checksum)
 */
static void pack_joint_can_frame(uint8_t out_frame[8],
                                 uint8_t joint_id,
                                 uint16_t pos_mdeg,
                                 uint32_t timestamp_us) {
    /*
     * TODO 2A：请删掉下面 3 行 (void) 占位后，按 Motorola 大端把 Byte[0..6] 填入 out_frame：
     *   out_frame[0] = joint_id;
     *   out_frame[1] = (uint8_t)((pos_mdeg >> 8U) & 0xFFU);
     *   out_frame[2] = (uint8_t)(pos_mdeg & 0xFFU);
     *   out_frame[3] = (uint8_t)((timestamp_us >> 24U) & 0xFFU);
     *   out_frame[4] = (uint8_t)((timestamp_us >> 16U) & 0xFFU);
     *   out_frame[5] = (uint8_t)((timestamp_us >>  8U) & 0xFFU);
     *   out_frame[6] = (uint8_t)(timestamp_us & 0xFFU);
     */
        out_frame[0] = joint_id;
        out_frame[1] = (uint8_t)((pos_mdeg >> 8U) & 0xFFU);
        out_frame[2] = (uint8_t)(pos_mdeg & 0xFFU);
        out_frame[3] = (uint8_t)((timestamp_us >> 24U) & 0xFFU);
        out_frame[4] = (uint8_t)((timestamp_us >> 16U) & 0xFFU);
        out_frame[5] = (uint8_t)((timestamp_us >>  8U) & 0xFFU);
        out_frame[6] = (uint8_t)(timestamp_us & 0xFFU);

    uint8_t xor_sum = 0U;
    for (int i = 0; i < 7; i++) {
        xor_sum ^= out_frame[i];
    }
    out_frame[7] = xor_sum;
}

static uint16_t unpack_pos_be16(const uint8_t frame[8]) {
    /*
     * TODO 2B：从 CAN 帧的 Byte[1]（高字节）和 Byte[2]（低字节）还原出 16 位 pos_mdeg：
     * 请删掉占位代码后写成：
     *   return (uint16_t)(((uint16_t)frame[1] << 8U) | (uint16_t)frame[2]);
     */
    return (uint16_t)(((uint16_t)frame[1] << 8U) | (uint16_t)frame[2]);
}

int main(void) {
    printf("================ Demo 1: Struct Padding vs Pack(1) ================\n");
    printf("can_padded_t    sizeof = %2u B (offsets: cmd=%u, ts=%u, tq=%u)  <-- 5B wasted!\n",
           (unsigned)sizeof(can_padded_t),
           (unsigned)offsetof(can_padded_t, cmd_id),
           (unsigned)offsetof(can_padded_t, timestamp_us),
           (unsigned)offsetof(can_padded_t, torque_mNm));
    printf("can_packed_t    sizeof = %2u B (offsets: cmd=%u, ts=%u, tq=%u)  <-- #pragma pack(1)\n",
           (unsigned)sizeof(can_packed_t),
           (unsigned)offsetof(can_packed_t, cmd_id),
           (unsigned)offsetof(can_packed_t, timestamp_us),
           (unsigned)offsetof(can_packed_t, torque_mNm));
    printf("can_reordered_t sizeof = %2u B (offsets: ts=%u, tq=%u, cmd=%u) <-- Reordered!\n",
           (unsigned)sizeof(can_reordered_t),
           (unsigned)offsetof(can_reordered_t, timestamp_us),
           (unsigned)offsetof(can_reordered_t, torque_mNm),
           (unsigned)offsetof(can_reordered_t, cmd_id));

    assert(sizeof(can_padded_t) == 12U);
    assert(sizeof(can_packed_t) == 7U);
    assert(sizeof(can_reordered_t) == 8U);

    printf("\n================ Test 1: Byte-Swap (Little <-> Big Endian) ================\n");
    uint16_t s16 = bswap16(0x1234U);
    uint32_t s32 = bswap32(0x12345678U);
    printf("bswap16(0x1234)     = 0x%04X (expected 0x3412)\n", (unsigned)s16);
    printf("bswap32(0x12345678) = 0x%08X (expected 0x78563412)\n", (unsigned)s32);
    assert(s16 == 0x3412U);
    assert(s32 == 0x78563412U);
    printf("[PASS] Endian swap verified!\n");

    printf("\n================ Test 2: Portable 8B CAN Frame Pack/Unpack ================\n");
    uint8_t tx_frame[8] = {0};
    /* 100000 us = 0x000186A0 */
    pack_joint_can_frame(tx_frame, 0x03U, 0x1234U, 100000U);
    print_hex_bytes("Wire CAN bytes", tx_frame, sizeof(tx_frame));

    const uint8_t expected_wire[8] = {0x03U, 0x12U, 0x34U, 0x00U, 0x01U, 0x86U, 0xA0U, 0x02U};
    assert(memcmp(tx_frame, expected_wire, 8U) == 0);

    uint16_t decoded_pos = unpack_pos_be16(tx_frame);
    printf("Decoded pos_mdeg = 0x%04X (expected 0x1234)\n", (unsigned)decoded_pos);
    assert(decoded_pos == 0x1234U);
    printf("[PASS] CAN Motorola frame pack & unpack verified!\n");

    printf("\n===========================================================================\n");
    printf("ALL STRUCT PACKING & CAN ENDIAN TESTS PASSED!\n");
    return 0;
}
