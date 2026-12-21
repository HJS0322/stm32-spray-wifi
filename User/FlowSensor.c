/**
 * FlowSensor.c — 流量传感器驱动
 * ================================
 * PA0 → EXTI0 上升沿中断 → 脉冲计数
 * TIM2 → 每秒中断一次 → 计算频率 → 换算成流量 (L/min)
 *
 * 换算公式:
 *   频率 = 脉冲数 / 采样时间 (秒)
 *   流量 = 频率 / K_FACTOR
 *
 * 其中 K_FACTOR = 7.5 (典型值, 不同传感器可能不同)
 */

#include "FlowSensor.h"

#define FLOW_SENSOR_K_FACTOR        7.5f   /* 传感器 K 因子 (脉冲/秒 per L/min) */
#define FLOW_SAMPLE_PERIOD_S        1.0f   /* 采样周期 (秒) */

/* ---- 全局变量 (ISR 中访问, 用 volatile) ---- */
static volatile uint32_t FlowSensor_PulseCount = 0;      /* 当前采样周期内的脉冲数 */
static volatile uint32_t FlowSensor_LastPulseCount = 0;  /* 上一个周期的脉冲数 */
static volatile float    FlowSensor_FlowLMin = 0.0f;     /* 当前流量 (L/min) */
static volatile uint8_t  FlowSensor_NewDataFlag = 0;     /* 新数据标志: 1=有新数据 */


/**
 * FlowSensor_EXTI_Init — PA0 外部中断初始化
 * 上升沿触发, 用于统计流量计脉冲
 */
static void FlowSensor_EXTI_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    EXTI_InitTypeDef EXTI_InitStructure;
    NVIC_InitTypeDef NVIC_InitStructure;

    /* 使能 GPIOA 和 AFIO 时钟 */
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_AFIO, ENABLE);

    /* PA0: 上拉输入 */
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_0;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    /* 将 PA0 映射到 EXTI_Line0 */
    GPIO_EXTILineConfig(GPIO_PortSourceGPIOA, GPIO_PinSource0);

    /* EXTI0: 上升沿触发中断 */
    EXTI_InitStructure.EXTI_Line = EXTI_Line0;
    EXTI_InitStructure.EXTI_LineCmd = ENABLE;
    EXTI_InitStructure.EXTI_Mode = EXTI_Mode_Interrupt;
    EXTI_InitStructure.EXTI_Trigger = EXTI_Trigger_Rising;
    EXTI_Init(&EXTI_InitStructure);

    /* NVIC: 优先级 = 1.2 */
    NVIC_InitStructure.NVIC_IRQChannel = EXTI0_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 1;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 2;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&NVIC_InitStructure);
}


/**
 * FlowSensor_TIM2_Init — TIM2 定时器初始化
 * 72MHz / 7200 = 10kHz → 计 10000 次 = 1 秒
 * 每秒触发一次 Update 中断
 */
static void FlowSensor_TIM2_Init(void)
{
    TIM_TimeBaseInitTypeDef TIM_TimeBaseStructure;
    NVIC_InitTypeDef NVIC_InitStructure;

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE);

    /* 预分频: 7200-1 → 72MHz/7200 = 10kHz */
    TIM_TimeBaseStructure.TIM_Prescaler = 7200 - 1;
    TIM_TimeBaseStructure.TIM_CounterMode = TIM_CounterMode_Up;
    /* 计数 10000 次 = 1 秒 */
    TIM_TimeBaseStructure.TIM_Period = 10000 - 1;
    TIM_TimeBaseStructure.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseInit(TIM2, &TIM_TimeBaseStructure);

    /* 使能 Update 中断 */
    TIM_ITConfig(TIM2, TIM_IT_Update, ENABLE);

    /* NVIC: 优先级 = 1.3 */
    NVIC_InitStructure.NVIC_IRQChannel = TIM2_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 1;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 3;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&NVIC_InitStructure);

    TIM_Cmd(TIM2, ENABLE);
}


/**
 * FlowSensor_Init — 流量传感器初始化
 */
void FlowSensor_Init(void)
{
    FlowSensor_PulseCount = 0;
    FlowSensor_LastPulseCount = 0;
    FlowSensor_FlowLMin = 0.0f;
    FlowSensor_NewDataFlag = 0;

    FlowSensor_EXTI_Init();
    FlowSensor_TIM2_Init();
}


/**
 * FlowSensor_GetFlowLMin — 获取当前流量 (可能有 1 秒延迟)
 */
float FlowSensor_GetFlowLMin(void)
{
    float flow_temp;
    __disable_irq();
    flow_temp = FlowSensor_FlowLMin;
    __enable_irq();
    return flow_temp;
}


/**
 * FlowSensor_GetLastPulseCount — 获取最近一次脉冲计数
 */
uint32_t FlowSensor_GetLastPulseCount(void)
{
    uint32_t pulse_temp;
    __disable_irq();
    pulse_temp = FlowSensor_LastPulseCount;
    __enable_irq();
    return pulse_temp;
}


/**
 * FlowSensor_ReadNewFlow — 读取新数据
 * 返回: 1=有新数据 (流量已更新), 0=没有新数据
 * 读取后自动清除标志位, 下次调用会等到下一次 TIM2 中断才能读到新值
 */
uint8_t FlowSensor_ReadNewFlow(float *flow_lmin, uint32_t *pulse_count)
{
    uint8_t has_new;
    __disable_irq();
    has_new = FlowSensor_NewDataFlag;

    if (has_new)
    {
        if (flow_lmin != 0)
            *flow_lmin = FlowSensor_FlowLMin;

        if (pulse_count != 0)
            *pulse_count = FlowSensor_LastPulseCount;

        FlowSensor_NewDataFlag = 0;             /* 清除标志, 等待下一次更新 */
    }
    __enable_irq();
    return has_new;
}


/**
 * FlowSensor_EXTI0_IRQHandler — PA0 外部中断服务函数
 * 每个脉冲 +1
 */
void FlowSensor_EXTI0_IRQHandler(void)
{
    if (EXTI_GetITStatus(EXTI_Line0) == SET)
    {
        FlowSensor_PulseCount++;
        EXTI_ClearITPendingBit(EXTI_Line0);
    }
}


/**
 * FlowSensor_TIM2_IRQHandler — TIM2 中断服务函数
 * 每秒触发一次: 读取脉冲数 → 计算频率 → 换算流量
 */
void FlowSensor_TIM2_IRQHandler(void)
{
    float frequency_hz;
    float flow_lmin;
    uint32_t pulse_count_snapshot;

    if (TIM_GetITStatus(TIM2, TIM_IT_Update) == SET)
    {
        /* 快照当前的脉冲数, 然后清零 */
        pulse_count_snapshot = FlowSensor_PulseCount;
        FlowSensor_PulseCount = 0;
        FlowSensor_LastPulseCount = pulse_count_snapshot;

        /* 频率(Hz) = 脉冲数 / 采样时间(秒) */
        frequency_hz = pulse_count_snapshot / FLOW_SAMPLE_PERIOD_S;
        /* 流量(L/min) = 频率 / K因子 */
        flow_lmin = frequency_hz / FLOW_SENSOR_K_FACTOR;

        FlowSensor_FlowLMin = flow_lmin;
        FlowSensor_NewDataFlag = 1;

        TIM_ClearITPendingBit(TIM2, TIM_IT_Update);
    }
}
