/*
 * W3-Day1 Lab 01: 寄存器位操作宏与内存映射 (STM32G474 GPIOA / PA5 / PC13 实景演练)
 *
 * 编译运行 (在 robotics-labs\w3_embedded_c_advanced 目录下):
 *   gcc -Wall -Wextra -std=c11 -g 01_reg_bitops.c -o 01_reg_bitops.exe
 *   .\01_reg_bitops.exe
 */

#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

/* ==================== 嵌入式 6 大标准位操作与寄存器宏 ==================== */
#define BIT(n)                 (1U << (n))
#define SET_BIT(REG, MASK)     ((REG) |= (MASK))
#define CLEAR_BIT(REG, MASK)   ((REG) &= ~(MASK))
#define TOGGLE_BIT(REG, MASK)  ((REG) ^= (MASK))
#define READ_BIT(REG, MASK)    ((REG) & (MASK))

/* 面试必背天书：把整数地址强转成易变 32 位指针并解引用，直读写硬件寄存器 */
#define REG32(ADDR)            (*(volatile uint32_t *)(ADDR))

/* 照抄 STM32G474 参考手册 RM0440 的 GPIOA 外设寄存器结构体排布 */
typedef struct {
    volatile uint32_t MODER;   /* +0x00: 模式寄存器（每 2 bit 控制 1 个引脚：00输入 01输出 10复用 11模拟） */
    volatile uint32_t OTYPER;  /* +0x04: 输出类型（推挽 / 开漏） */
    volatile uint32_t OSPEEDR; /* +0x08: 翻转速度 */
    volatile uint32_t PUPDR;   /* +0x0C: 上拉 / 下拉 */
    volatile uint32_t IDR;     /* +0x10: 输入数据寄存器（只读引脚电平） */
    volatile uint32_t ODR;     /* +0x14: 输出数据寄存器（控制引脚输出高低电平） */
} GPIO_TypeDef;

/* 工具函数：以 4 位一组打印 32 位寄存器的真实二进制波形 */
static void print_bin32(const char *label, uint32_t val) {
    printf("%-18s = 0x%08X  (", label, (unsigned)val);
    for (int b = 31; b >= 0; b--) {
        putchar(((val >> b) & 1U) ? '1' : '0');
        if (b > 0 && (b % 4) == 0) {
            putchar(' ');
        }
    }
    printf(")\n");
}

int main(void) {
    /*
     * 在 PC 内存中开辟 6 个 uint32_t，假装成 STM32G474 的 GPIOA 外设寄存器块：
     *   MODER 填入 RM0440 手册真实复位默认值 0xABFFFFFF（PA5 默认处于 11 模拟模式）
     *   ODR   预先设成 0x00000001（假装 PA0 引脚已经点亮，稍后改 PA5 时绝对不能把它误灭！）
     */
    static uint32_t fake_gpioa_mem[6] = {0xABFFFFFFU, 0U, 0U, 0U, 0U, 0x00000001U};

    uintptr_t     gpioa_base = (uintptr_t)fake_gpioa_mem;
    GPIO_TypeDef *GPIOA      = (GPIO_TypeDef *)fake_gpioa_mem;

    printf("================ Demo 1: REG32(ADDR) vs GPIOA->MODER ================\n");
    uint32_t via_macro  = REG32(gpioa_base + 0x00U);
    uint32_t via_struct = GPIOA->MODER;
    assert(via_macro == via_struct);
    print_bin32("Init MODER", GPIOA->MODER);

    printf("\n================ TODO 1: Config PA5 as Output (01) ================\n");
    /*
     * 背景：NUCLEO-G474RE 板载绿灯焊在 PA5，每个引脚在 MODER 里占 2 个 bit，
     *       所以 PA5 控制位是 bit[11:10]（5 * 2 = 10），复位后默认为 11（模拟模式）。
     *       注意：如果直接写 SET_BIT(GPIOA->MODER, 0x1U << 10U)，11 | 01 还是 11，根本改不掉！
     *
     * TODO 1（请补全以下 2 行，遵循“多比特先清零、再置位”铁律）：
     *   CLEAR_BIT(GPIOA->MODER, 0x3U << 10U);  // 掩码 0x3 = 0b11，先把 bit[11:10] 清成 00
     *   SET_BIT(GPIOA->MODER,   0x1U << 10U);  // 再把 bit[11:10] 写成 01 (通用输出模式)
     */
    CLEAR_BIT(GPIOA->MODER, 0x3U << 10U);
    SET_BIT(GPIOA->MODER,   0x1U << 10U);
    print_bin32("After MODER", GPIOA->MODER);
    assert(GPIOA->MODER == 0xABFFF7FFU);
    printf("[PASS] PA5 MODER[11:10] set to 01 without disturbing other 30 bits!\n");

    printf("\n================ TODO 2: Blink PA5 LED & Read PC13 ================\n");
    print_bin32("Init ODR (PA0=1)", GPIOA->ODR);

    /*
     * TODO 2A：点亮 PA5 绿灯（把 ODR 第 5 位置 1，同时不能误灭原本亮着的 PA0！）：
     *   SET_BIT(GPIOA->ODR, BIT(5));
     */
    SET_BIT(GPIOA->ODR, BIT(5));
    print_bin32("ODR after SET", GPIOA->ODR);
    assert(GPIOA->ODR == 0x00000021U);

    /*
     * TODO 2B：用异或宏把 PA5 电平翻转（从 1 变 0，PA0 依然保持 1）：
     *   TOGGLE_BIT(GPIOA->ODR, BIT(5));
     */
    TOGGLE_BIT(GPIOA->ODR, BIT(5));
    print_bin32("ODR after TOGGLE", GPIOA->ODR);
    assert(GPIOA->ODR == 0x00000001U);

    /*
     * TODO 2C：读取 NUCLEO 蓝色按键 PC13 的电平状态（假设此时输入寄存器第 13 位为 1）：
     *   将下面这行改成使用 READ_BIT 宏判断 bit13 是否非 0：
     *   pc13_high = (READ_BIT(fake_gpioc_idr, BIT(13)) != 0U);
     */
    volatile uint32_t fake_gpioc_idr = BIT(13);
    bool pc13_high = false;
    pc13_high = (READ_BIT(fake_gpioc_idr, BIT(13)) != 0U);

    assert(pc13_high == true);
    printf("[PASS] PA5 set/toggle & PC13 read verified cleanly!\n");

    printf("\n=====================================================================\n");
    printf("ALL STM32G474 REGISTER BIT-OP TESTS PASSED!\n");
    return 0;
}
