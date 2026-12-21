/**
 * Fan.h — 涵道风机控制 (Freewing 2949 + Hobbywing Skywalker 60A)
 * ================================================================
 * 信号: TIM3_CH3 → PB0, 50Hz, 1us 分辨率
 * 电调标称油门: 1100us (停止/最低) ~ 1940us (最高)
 *
 * 安全设计:
 *   - 上电先输出 1100us, 保持 FAN_ARM_TIME_MS 让电调完成自检/解锁
 *   - 解锁前忽略加速命令, 只允许保持 1100us
 *   - 目标转速按 FAN_RAMP_US_PER_10MS 斜坡变化, 避免大电流冲击
 *   - STOPALL 使用 Fan_EmergencyStop() 立即回 1100us
 *
 * 注意: 如果实际电调校准范围不是 1100~1940, 只改下面三个宏.
 */

#ifndef __FAN_H
#define __FAN_H

#include "stm32f10x.h"

#define FAN_PWM_MIN_US          1100      /* 电调最低油门/停止位 (us) */
#define FAN_PWM_MAX_US          1940      /* 电调最高油门 (us) */
#define FAN_PWM_STOP_US         1100      /* 停止脉宽 (us) */

#define FAN_ARM_TIME_MS         3000      /* 上电后保持最低油门的解锁时间 (ms) */
#define FAN_RAMP_US_PER_10MS    4         /* 每 10ms 允许变化的脉宽 (us) */

void Fan_Init(void);
uint8_t Fan_SetPWM_us(uint16_t pwm_us);      /* 返回 0=未解锁/被拒绝 */
uint8_t Fan_SetPercent(uint8_t percent);     /* 0~100%, 0=停止 */
void Fan_Stop(void);                         /* 缓降到 1100us */
void Fan_EmergencyStop(void);                /* 立即回 1100us */
void Fan_Update(void);                       /* 主循环每 10ms 调用一次 */

uint16_t Fan_GetPWM_us(void);                /* 当前输出 */
uint16_t Fan_GetTargetPWM_us(void);          /* 目标输出 */
uint16_t Fan_GetPercent_x100(void);          /* 当前油门 x100 (0~10000) */
uint8_t  Fan_IsArmed(void);                  /* 1=电调解锁时间已到 */
uint8_t  Fan_IsRunning(void);                /* 1=当前输出高于停止位 */

#endif
