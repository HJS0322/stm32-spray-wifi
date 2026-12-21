/**
 * FlowSensor.h — 流量传感器模块
 * ================================
 * 硬件: YF-S201 / OF10ZAT 等霍尔流量计
 * 接线: 信号线 → PA0 (外部中断计数)
 *
 * 原理:
 *   PA0 上升沿触发 EXTI0 中断, 脉冲次数++
 *   TIM2 每秒中断一次, 根据脉冲数计算频率和流量
 *   频率(Hz) = 脉冲数 / 采样时间(s)
 *   流量(L/min) = 频率 / K 因子 (7.5 脉冲/秒 每 L/min)
 */

#ifndef __FLOWSENSOR_H
#define __FLOWSENSOR_H

#include "stm32f10x.h"

/* ---- 初始化 ---- */
void FlowSensor_Init(void);

/* ---- 读取当前流量 (L/min), 可能返回旧值 ---- */
float FlowSensor_GetFlowLMin(void);

/* ---- 读取最近一次脉冲计数 ---- */
uint32_t FlowSensor_GetLastPulseCount(void);

/* ---- 读取新数据: 返回 1=有新数据, 0=没有 ---- */
uint8_t FlowSensor_ReadNewFlow(float *flow_lmin, uint32_t *pulse_count);

/* ---- 中断服务函数 (由 stm32f10x_it.c 转发) ---- */
void FlowSensor_EXTI0_IRQHandler(void);
void FlowSensor_TIM2_IRQHandler(void);

#endif
