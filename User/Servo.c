/**
 * Servo.c — 舵机驱动 (TIM3_CH1)
 * ===============================
 * 标准舵机: 0.5ms=0°, 1.5ms=90°, 2.5ms=180°
 * 也可根据实际舵机调整 SERVO_MIN_PULSE / SERVO_MAX_PULSE
 */

#include "stm32f10x.h"

/* ==== 舵机参数 ====
 * 500us → 0°,  2500us → 180°
 * 如需不同范围调整这两个值即可
 */
#define SERVO_MIN_PULSE    500     /* 最小脉宽 (us) */
#define SERVO_MAX_PULSE    2500   /* 最大脉宽 (us) */


/**
 * Servo_Init — 初始化 TIM3_CH1 为 50Hz PWM 舵机信号
 *   PWM 周期 = 20ms (50Hz)
 *   初始脉宽 = 1.5ms (中位)
 */
void Servo_Init(void)
{
    /* 1. 开启时钟 */
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM3, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);

    /* 2. PA6 → TIM3_CH1 (复用推挽) */
    GPIO_InitTypeDef GPIO_InitStructure;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_6;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    /* 3. 时基配置
     *    72MHz / 72 = 1MHz → 1us 分辨率
     *    周期 = 20000us → 50Hz
     */
    TIM_TimeBaseInitTypeDef TIM_TimeBaseInitStructure;
    TIM_TimeBaseInitStructure.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseInitStructure.TIM_CounterMode = TIM_CounterMode_Up;
    TIM_TimeBaseInitStructure.TIM_Prescaler = 72 - 1;          /* 1MHz */
    TIM_TimeBaseInitStructure.TIM_Period = 20000 - 1;          /* 20ms */
    TIM_TimeBaseInitStructure.TIM_RepetitionCounter = 0;
    TIM_TimeBaseInit(TIM3, &TIM_TimeBaseInitStructure);

    /* 4. CH1 输出 PWM, 初始中位 1.5ms */
    TIM_OCInitTypeDef TIM_OCInitStructure;
    TIM_OCStructInit(&TIM_OCInitStructure);
    TIM_OCInitStructure.TIM_OCMode = TIM_OCMode_PWM1;
    TIM_OCInitStructure.TIM_OCPolarity = TIM_OCPolarity_High;
    TIM_OCInitStructure.TIM_OutputState = TIM_OutputState_Enable;
    TIM_OCInitStructure.TIM_Pulse = 1500;                       /* 中位 */
    TIM_OC1Init(TIM3, &TIM_OCInitStructure);

    /* 5. 预装载 + 启动 */
    TIM_OC1PreloadConfig(TIM3, TIM_OCPreload_Enable);
    TIM_ARRPreloadConfig(TIM3, ENABLE);
    TIM_Cmd(TIM3, ENABLE);
}


/**
 * Servo_SetPulse — 设置舵机脉宽 (us)
 * 自动限幅到 SERVO_MIN_PULSE ~ SERVO_MAX_PULSE
 */
void Servo_SetPulse(uint16_t Pulse)
{
    if (Pulse < SERVO_MIN_PULSE) Pulse = SERVO_MIN_PULSE;
    if (Pulse > SERVO_MAX_PULSE) Pulse = SERVO_MAX_PULSE;

    TIM_SetCompare1(TIM3, Pulse);
}


/**
 * Servo_SetAngle — 设置舵机角度
 * 0° ~ 180° 线性映射到 SERVO_MIN_PULSE ~ SERVO_MAX_PULSE
 */
void Servo_SetAngle(float Angle)
{
    uint16_t Pulse;

    if (Angle < 0)   Angle = 0;
    if (Angle > 180) Angle = 180;

    /* 线性插值: Pulse = Min + (Max-Min) * Angle / 180 */
    Pulse = SERVO_MIN_PULSE +
            (uint16_t)((SERVO_MAX_PULSE - SERVO_MIN_PULSE) * Angle / 180.0f);

    TIM_SetCompare1(TIM3, Pulse);
}
