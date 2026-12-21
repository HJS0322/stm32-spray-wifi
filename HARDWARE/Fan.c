/**
 * Fan.c — 涵道风机 PWM 控制
 * ===========================
 * TIM3_CH3 (PB0) 输出 50Hz 油门信号, 1100~1940us.
 *
 * 斜坡控制:
 *   主循环每 10ms 调用 Fan_Update(), 当前脉宽向目标脉宽靠近
 *   FAN_RAMP_US_PER_10MS (默认 4us/10ms, 全程约 2.1 秒).
 *   这样即使指令从 1100 直接跳到 1940, 电调看到的也是缓慢增加的油门.
 */

#include "Fan.h"
#include "PWM.h"
#include "Delay.h"

static uint16_t g_FanPWM_us       = FAN_PWM_STOP_US;   /* 当前输出 */
static uint16_t g_FanTarget_us    = FAN_PWM_STOP_US;   /* 目标输出 */
static uint32_t g_FanInitTick     = 0;                 /* 上电时刻 */


/**
 * Fan_Init — 初始化风机输出为最低油门, 并开始解锁计时
 */
void Fan_Init(void)
{
    g_FanPWM_us    = FAN_PWM_STOP_US;
    g_FanTarget_us = FAN_PWM_STOP_US;
    g_FanInitTick  = g_msTicks;

    PWM_SetCompare3(FAN_PWM_STOP_US);
}


/**
 * Fan_IsArmed — 电调是否已经过了上电自检/解锁时间
 */
uint8_t Fan_IsArmed(void)
{
    if ((uint32_t)(g_msTicks - g_FanInitTick) >= FAN_ARM_TIME_MS)
        return 1;

    return 0;
}


/**
 * Fan_SetPWM_us — 设置目标脉宽 (不会立刻跳变, 由 Fan_Update 斜坡逼近)
 * 返回: 1=接受, 0=未解锁/命令被拒绝
 */
uint8_t Fan_SetPWM_us(uint16_t pwm_us)
{
    if (pwm_us <= FAN_PWM_STOP_US)
    {
        g_FanTarget_us = FAN_PWM_STOP_US;
        return 1;
    }

    if (!Fan_IsArmed())
        return 0;

    if (pwm_us < FAN_PWM_MIN_US) pwm_us = FAN_PWM_MIN_US;
    if (pwm_us > FAN_PWM_MAX_US) pwm_us = FAN_PWM_MAX_US;

    g_FanTarget_us = pwm_us;
    return 1;
}


/**
 * Fan_SetPercent — 按 0~100% 设置目标油门
 * 返回: 1=接受, 0=未解锁/命令被拒绝
 */
uint8_t Fan_SetPercent(uint8_t percent)
{
    uint32_t span;
    uint16_t target;

    if (percent > 100) percent = 100;

    if (percent == 0)
    {
        Fan_Stop();
        return 1;
    }

    if (!Fan_IsArmed())
        return 0;

    span = (uint32_t)(FAN_PWM_MAX_US - FAN_PWM_MIN_US);
    target = (uint16_t)(FAN_PWM_MIN_US +
                        (span * (uint32_t)percent + 50) / 100);

    g_FanTarget_us = target;
    return 1;
}


/**
 * Fan_Stop — 缓降到最低油门
 */
void Fan_Stop(void)
{
    g_FanTarget_us = FAN_PWM_STOP_US;
}


/**
 * Fan_EmergencyStop — 立即回最低油门 (用于 STOPALL)
 */
void Fan_EmergencyStop(void)
{
    g_FanPWM_us    = FAN_PWM_STOP_US;
    g_FanTarget_us = FAN_PWM_STOP_US;

    PWM_SetCompare3(FAN_PWM_STOP_US);
}


/**
 * Fan_Update — 每 10ms 调用一次, 让当前脉宽向目标脉宽斜坡靠近
 */
void Fan_Update(void)
{
    uint16_t old = g_FanPWM_us;

    if (g_FanPWM_us < g_FanTarget_us)
    {
        g_FanPWM_us = (uint16_t)(g_FanPWM_us + FAN_RAMP_US_PER_10MS);
        if (g_FanPWM_us > g_FanTarget_us)
            g_FanPWM_us = g_FanTarget_us;
    }
    else if (g_FanPWM_us > g_FanTarget_us)
    {
        g_FanPWM_us = (uint16_t)(g_FanPWM_us - FAN_RAMP_US_PER_10MS);
        if (g_FanPWM_us < g_FanTarget_us)
            g_FanPWM_us = g_FanTarget_us;
    }

    if (g_FanPWM_us != old)
        PWM_SetCompare3(g_FanPWM_us);
}


uint16_t Fan_GetPWM_us(void)
{
    return g_FanPWM_us;
}


uint16_t Fan_GetTargetPWM_us(void)
{
    return g_FanTarget_us;
}


/**
 * Fan_GetPercent_x100 — 当前油门百分比 x100
 * 映射: 1100us→0, 1940us→10000
 */
uint16_t Fan_GetPercent_x100(void)
{
    uint32_t span;
    uint32_t value;

    if (g_FanPWM_us <= FAN_PWM_MIN_US) return 0;
    if (g_FanPWM_us >= FAN_PWM_MAX_US) return 10000;

    span = (uint32_t)(FAN_PWM_MAX_US - FAN_PWM_MIN_US);
    value = (uint32_t)(g_FanPWM_us - FAN_PWM_MIN_US) * 10000UL;
    value = (value + span / 2) / span;

    return (uint16_t)value;
}


uint8_t Fan_IsRunning(void)
{
    return (g_FanPWM_us > FAN_PWM_STOP_US) ? 1 : 0;
}
