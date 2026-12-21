/**
 * Delay.h — SysTick 延时模块
 * ============================
 * 使用 Cortex-M3 自带的 SysTick 定时器
 * 每 1ms 产生一次中断, g_msTicks++
 */

#ifndef __DELAY_H
#define __DELAY_H

#include "stm32f10x.h"

extern volatile uint32_t g_msTicks;     /* 毫秒计数器, 在中断中自增 */

void Delay_Init(void);                  /* 初始化 SysTick, 1ms 间隔 */
void Delay_ms(uint32_t ms);             /* 阻塞延时 ms 毫秒 */

#endif
