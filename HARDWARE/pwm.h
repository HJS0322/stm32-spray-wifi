/**
 * PWM.h — PWM 输出模块 (TIM3)
 * ============================
 * TIM3_CH1 (PA6) → 水泵 PWM
 * TIM3_CH2 (PA7) → 喷头 PWM
 * TIM3_CH3 (PB0) → 涵道风机 PWM
 * 频率: 50Hz (20ms 周期), 1us 精度
 * 水泵/喷头范围: 1050us ~ 1950us
 * 风机范围: 1100us ~ 1940us
 */

#ifndef __PWM_H
#define __PWM_H

#include "stm32f10x.h"

/* 安全停止脉宽: 本机电调有效范围下限, 上电时先输出该值 */
#define PWM_SAFE_STOP_US        1050
#define PWM_FAN_SAFE_STOP_US    1100

void PWM_Init(void);
void PWM_SetCompare1(uint16_t Compare);      /* 设置水泵 PWM (us) */
void PWM_SetCompare2(uint16_t Compare);      /* 设置喷头 PWM (us) */
void PWM_SetCompare3(uint16_t Compare);      /* 设置风机 PWM (us) */
uint16_t PWM_GetCompare1(void);             /* 读取水泵当前值 */
uint16_t PWM_GetCompare2(void);             /* 读取喷头当前值 */
uint16_t PWM_GetCompare3(void);             /* 读取风机当前值 */

#endif
