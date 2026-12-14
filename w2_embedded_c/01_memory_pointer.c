/*
 * W2-Day1 Lab 01: 内存布局、指针“地址纸条”与指针步长 (Memory, Pointers & Stride)
 *
 * 编译运行 (在 robotics-labs\w2_embedded_c 目录下):
 *   gcc -Wall -Wextra -std=c11 -g 01_memory_pointer.c -o 01_memory_pointer.exe
 *   .\01_memory_pointer.exe
 */

#include <stdint.h>
#include <stdio.h>

/* 全局变量：存放在静态数据区 (.data)，整个程序运行期间地址固定不动 */
uint32_t g_system_tick = 1000;

int main(void) {
    /* 局部变量：存放在栈区 (Stack)，函数进入时分配，退出时释放 */
    uint8_t  status_reg   = 0xA5;    /* 1 字节 (8 bit)，类似硬件状态寄存器 */
    uint16_t adc_raw      = 2048;    /* 2 字节 (16 bit)，类似 12-bit ADC 采样值 */
    uint32_t timestamp_us = 500000;  /* 4 字节 (32 bit)，类似 TIM2 微秒时间戳 */

    printf("================ Exp 1: RAM Addresses & Sizes ================\n");
    printf("[Global .data] g_system_tick : addr=%p, size=%u B, val=%u\n",
           (void *)&g_system_tick, (unsigned)sizeof(g_system_tick), (unsigned)g_system_tick);
    printf("[Local  Stack] status_reg    : addr=%p, size=%u B, val=0x%02X\n",
           (void *)&status_reg, (unsigned)sizeof(status_reg), (unsigned)status_reg);
    printf("[Local  Stack] adc_raw       : addr=%p, size=%u B, val=%u\n",
           (void *)&adc_raw, (unsigned)sizeof(adc_raw), (unsigned)adc_raw);
    printf("[Local  Stack] timestamp_us  : addr=%p, size=%u B, val=%u\n",
           (void *)&timestamp_us, (unsigned)sizeof(timestamp_us), (unsigned)timestamp_us);

    printf("\n================ Exp 2: Pointer = Address Slip ===============\n");
    /* 指针变量 p_adc 本身存的不是 2048，而是 adc_raw 在内存里的“门牌号” */
    uint16_t *p_adc = &adc_raw;
    printf("Before: adc_raw=%u, p_adc(addr)=%p, *p_adc(val)=%u\n",
           (unsigned)adc_raw, (void *)p_adc, (unsigned)*p_adc);

    /* 通过地址总线“隔空写入”：修改 *p_adc 会直接改变 adc_raw 所在物理内存 */
    *p_adc = 4095;
    printf("After : adc_raw=%u, p_adc(addr)=%p, *p_adc(val)=%u\n",
           (unsigned)adc_raw, (void *)p_adc, (unsigned)*p_adc);
    printf("Size of pointer itself sizeof(p_adc) = %u B (64-bit PC addr bus)\n",
           (unsigned)sizeof(p_adc));

    printf("\n================ Exp 3: Array & Pointer Stride ===============\n");
    /* 数组在内存中严格连续排列；数组名 can_rx_buf 会退化为首元素地址 &can_rx_buf[0] */
    uint16_t can_rx_buf[4] = {100, 200, 300, 400};
    uint16_t *p = can_rx_buf;

    for (int i = 0; i < 4; i++) {
        printf("can_rx_buf[%d]: addr=%p, val=%u\n",
               i, (void *)(p + i), (unsigned)*(p + i));
    }
    printf("Pointer step (p+1) - p = %u bytes (== sizeof(uint16_t)!)\n",
           (unsigned)((uintptr_t)(p + 1) - (uintptr_t)p));

    /* 硬件视角彩蛋：用 uint8_t* (步长 1 字节) 透视 can_rx_buf[0] (= 100 = 0x0064) 的底层字节 */
    uint8_t *p_byte = (uint8_t *)can_rx_buf;
    printf("Little-Endian peek of can_rx_buf[0]=100 (0x0064): byte[0]=0x%02X, byte[1]=0x%02X\n",
           (unsigned)p_byte[0], (unsigned)p_byte[1]);

    printf("\n================ Exp 4: Your Day-1 TODO Tasks ================\n");
    
    uint32_t *p_ts = &timestamp_us;
    *p_ts = 2000000;
    printf("timestamp_us=%u, p_ts(addr)=%p, *p_ts(val)=%u\n",
           (unsigned)timestamp_us, (void *)p_ts, (unsigned)*p_ts);
   
     uint32_t joint_pos[4] = {10, 20, 30, 40};
     uint32_t *p_pos = joint_pos;
     *(p_pos + 2) = 999;
     for (int i = 0; i < 4; i++) {
        printf("joint_pos[%d]: addr=%p, val=%u\n",
               i, (void *)(p_pos + i), (unsigned)*(p_pos + i));
    }
    printf("Pointer step (p_pos+1) - p_pos = %u bytes (== sizeof(uint32_t)!)\n",
           (unsigned)((uintptr_t)(p_pos + 1) - (uintptr_t)p_pos));

    printf("(Complete TODO A & B above, recompile, and check the output!)\n");
    return 0;
}
