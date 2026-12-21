/**
 * PID.h — 位置式 PID 控制器
 * ===================================
 * 实现公式: Out = Kp*err + ∫(Ki*err)*dt + Kd*(err-pre_err)/dt
 * 带积分限幅、输出限幅和条件积分抗饱和
 */

#ifndef __PID_H
#define __PID_H

#include "stm32f10x.h"

typedef struct
{
    float Kp;           /* 比例系数 */
    float Ki;           /* 积分系数 */
    float Kd;           /* 微分系数 */

    float Ts;           /* 默认采样周期 (秒) */

    float Integral;     /* 积分累加值 */
    float PrevError;    /* 上一次误差 (用于微分计算) */

    float OutMin;       /* 输出下限 */
    float OutMax;       /* 输出上限 */

    float IntMin;       /* 积分限幅下限 */
    float IntMax;       /* 积分限幅上限 */
} PID_TypeDef;

/**
 * PID_Init — 初始化 PID 结构体
 */
void PID_Init(PID_TypeDef *pid,
              float kp, float ki, float kd,
              float ts,
              float out_min, float out_max,
              float int_min, float int_max);

/**
 * PID_Reset — 清零积分和上一次误差 (切换模式时调用)
 */
void PID_Reset(PID_TypeDef *pid);

/**
 * PID_CalcWithDt — 用实际采样间隔 dt 计算 PID 输出
 * setpoint:  目标值
 * feedback:  实际值
 * dt:        本次与上次计算的间隔 (秒)
 * 返回:      PID 输出值
 */
float PID_CalcWithDt(PID_TypeDef *pid, float setpoint, float feedback, float dt);

/**
 * PID_Calc — 使用结构体内固定 Ts 的兼容接口
 */
float PID_Calc(PID_TypeDef *pid, float setpoint, float feedback);

#endif
