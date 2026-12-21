/**
 * Nozzle.h — 喷头控制模块
 * ========================
 * 通过 PWM 控制喷头电机转速
 * 有效范围: 1050us (最低/停止) ~ 1950us (最高)
 * 本机喷头电调以 1050us 作为最低端/停止位
 *
 * 转速拟合公式 (实测数据线性拟合):
 *   RPM = K * PWM_us + B
 *   其中 K = 20.946976, B = -22134.734434
 *   反算: PWM_us = (RPM - B) / K
 */

#ifndef __NOZZLE_H
#define __NOZZLE_H

#include "stm32f10x.h"

#define NOZZLE_MIN_US       1050      /* 有效控制范围下限/停止位 (us) */
#define NOZZLE_MAX_US       1950      /* 有效控制范围上限 (us) */
#define NOZZLE_PWM_STOP_US  1050      /* 停止脉宽 (us): 电调最低端 */
#define NOZZLE_DEFAULT_US   NOZZLE_PWM_STOP_US   /* 初始值 = 停止 */

void Nozzle_Init(void);
void Nozzle_Stop(void);                        /* 输出停止脉宽, 真正停转 */
void Nozzle_SetPWM_us(uint16_t pwm_us);        /* 直接设置 PWM (会限幅到 1050~1950) */
void Nozzle_AddPWM(int16_t delta_us);          /* PWM 增量调节 (±) */
uint16_t Nozzle_GetPWM_us(void);               /* 读取当前 PWM */
uint16_t Nozzle_GetThrottle_x100(void);        /* 读取油门百分比 x100 (0~10000) */

float Nozzle_PWMusToRPM(uint16_t pwm_us);      /* PWM → 转速 (rpm) */
uint16_t Nozzle_RPMToPWMus(float rpm);          /* 转速 → PWM (rpm<=0 返回停止脉宽) */
void Nozzle_SetRPM(float rpm);                  /* 按转速设置 (rpm<=0 停止) */
int32_t Nozzle_GetEstimatedRPM(void);           /* 估算当前转速 */

#endif
