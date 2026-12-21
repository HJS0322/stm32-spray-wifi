/**
 * pwm.c — PWM 驱动器 (TIM3)
 * ==========================
 * TIM3_CH1 (PA6): 水泵 PWM
 * TIM3_CH2 (PA7): 喷头 PWM
 * TIM3_CH3 (PB0): 涵道风机 PWM
 *
 * 时基配置:
 *   72MHz / 72 = 1MHz → 1us 分辨率
 *   计数器周期 = 20000 → 20ms → 50Hz
 *   PWM 高电平时间 = 比较值 (us)
 *
 * 水泵/喷头有效范围: 1050 ~ 1950 us
 * 风机有效范围:     1100 ~ 1940 us
 */
 
#include "PWM.h"

/* 当前 PWM 值缓存 */
static uint16_t PWM_CH1_Current = PWM_SAFE_STOP_US;     /* 水泵: 上电先输出停止脉宽 */
static uint16_t PWM_CH2_Current = PWM_SAFE_STOP_US;     /* 喷头: 上电先输出停止脉宽 */
static uint16_t PWM_CH3_Current = PWM_FAN_SAFE_STOP_US; /* 风机: 上电先输出最低油门 */


/**
 * PWM_Init — TIM3 PWM 初始化
 * 两个通道均配置为 50Hz PWM 输出
 */
void PWM_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    TIM_TimeBaseInitTypeDef TIM_TimeBaseStructure;
    TIM_OCInitTypeDef TIM_OCInitStructure;

    /* 开启时钟 */
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM3, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOB, ENABLE);

    /* PA6 + PA7: 复用推挽输出 (水泵/喷头) */
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_6 | GPIO_Pin_7;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    /* PB0: 复用推挽输出 (TIM3_CH3 风机) */
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_0;
    GPIO_Init(GPIOB, &GPIO_InitStructure);

    /* 时基: 1MHz 计数, 20000 周期 = 20ms = 50Hz */
    TIM_TimeBaseStructure.TIM_Prescaler = 72 - 1;       /* 72MHz / 72 = 1MHz */
    TIM_TimeBaseStructure.TIM_CounterMode = TIM_CounterMode_Up;
    TIM_TimeBaseStructure.TIM_Period = 20000 - 1;       /* 20000us / 1us = 20000 */
    TIM_TimeBaseStructure.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseInit(TIM3, &TIM_TimeBaseStructure);

    /* 先把输出比较结构体全部初始化为默认值, 避免 CH3 的互补/空闲字段是随机值 */
    TIM_OCStructInit(&TIM_OCInitStructure);

    /* CH1 (水泵) */
    TIM_OCInitStructure.TIM_OCMode = TIM_OCMode_PWM1;
    TIM_OCInitStructure.TIM_OutputState = TIM_OutputState_Enable;
    TIM_OCInitStructure.TIM_OCPolarity = TIM_OCPolarity_High;
    TIM_OCInitStructure.TIM_Pulse = PWM_CH1_Current;
    TIM_OC1Init(TIM3, &TIM_OCInitStructure);
    TIM_OC1PreloadConfig(TIM3, TIM_OCPreload_Enable);

    /* CH2 (喷头) */
    TIM_OCInitStructure.TIM_Pulse = PWM_CH2_Current;
    TIM_OC2Init(TIM3, &TIM_OCInitStructure);
    TIM_OC2PreloadConfig(TIM3, TIM_OCPreload_Enable);

    /* CH3 (风机) — PB0 */
    TIM_OCInitStructure.TIM_Pulse = PWM_CH3_Current;
    TIM_OC3Init(TIM3, &TIM_OCInitStructure);
    TIM_OC3PreloadConfig(TIM3, TIM_OCPreload_Enable);

    /* 自动重装预装载使能, 启动定时器 */
    TIM_ARRPreloadConfig(TIM3, ENABLE);
    TIM_Cmd(TIM3, ENABLE);
}


/**
 * PWM_SetCompare1 — 设置水泵 PWM (TIM3_CH1)
 */
void PWM_SetCompare1(uint16_t Compare)
{
    PWM_CH1_Current = Compare;
    TIM_SetCompare1(TIM3, Compare);
}


/**
 * PWM_SetCompare2 — 设置喷头 PWM (TIM3_CH2)
 */
void PWM_SetCompare2(uint16_t Compare)
{
    PWM_CH2_Current = Compare;
    TIM_SetCompare2(TIM3, Compare);
}


/**
 * PWM_SetCompare3 — 设置风机 PWM (TIM3_CH3)
 */
void PWM_SetCompare3(uint16_t Compare)
{
    PWM_CH3_Current = Compare;
    TIM_SetCompare3(TIM3, Compare);
}


uint16_t PWM_GetCompare1(void)
{
    return PWM_CH1_Current;
}


uint16_t PWM_GetCompare2(void)
{
    return PWM_CH2_Current;
}


uint16_t PWM_GetCompare3(void)
{
    return PWM_CH3_Current;
}
