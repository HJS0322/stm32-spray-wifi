/**
 * Delay.c — SysTick 延时驱动
 * ============================
 * SysTick 是 Cortex-M3 内置的 24 位递减定时器
 * SystemCoreClock / 1000 = 72MHz / 1000 = 72000
 * 每 72000 个周期 = 1ms 产生一次中断
 */

#include "stm32f10x.h"
#include "Delay.h"

volatile uint32_t g_msTicks = 0;        /* 全局毫秒计数, 在 SysTick_Handler 中自增 */


/**
 * Delay_Init — 初始化 SysTick
 * 重载值 = SystemCoreClock / 1000 → 1ms 一次中断
 */
void Delay_Init(void)
{
    SysTick_Config(SystemCoreClock / 1000);
}


/**
 * Delay_ms — 阻塞延时 ms 毫秒
 * 依赖 SysTick 中断更新 g_msTicks
 */
void Delay_ms(uint32_t ms)
{
    uint32_t start;
    start = g_msTicks;
    while ((g_msTicks - start) < ms);
}
