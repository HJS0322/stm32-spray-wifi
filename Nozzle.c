/**
 * Nozzle.c — 喷头电机控制
 * ========================
 * 通过 PWM 占空比控制无刷电机转速
 * 转速与 PWM 呈线性关系: RPM = 20.947 * PWM - 22134.7
 *
 * 控制接口:
 *   - 停止:           Stop (1050us, 电调最低端)
 *   - 直接 PWM 方式:  SetPWM_us / AddPWM (1050~1950us)
 *   - 转速方式:       SetRPM / GetEstimatedRPM
 */

#include "Nozzle.h"
#include "PWM.h"

/* ==== 转速拟合系数 (实测标定) ====
 * RPM = NOZZLE_FIT_K * PWM_us + NOZZLE_FIT_B
 */
#define NOZZLE_FIT_K   20.946976f
#define NOZZLE_FIT_B  (-22134.734434f)

static uint16_t g_NozzlePWM_us = NOZZLE_PWM_STOP_US;


/**
 * Nozzle_ClampPWM — PWM 限幅到有效控制范围
 */
static uint16_t Nozzle_ClampPWM(int32_t pwm_us)
{
    if (pwm_us < NOZZLE_MIN_US) pwm_us = NOZZLE_MIN_US;
    if (pwm_us > NOZZLE_MAX_US) pwm_us = NOZZLE_MAX_US;
    return (uint16_t)pwm_us;
}


/**
 * Nozzle_RoundFloatToInt — float 四舍五入到 int32
 */
static int32_t Nozzle_RoundFloatToInt(float x)
{
    if (x >= 0.0f)
        return (int32_t)(x + 0.5f);
    else
        return (int32_t)(x - 0.5f);
}


/**
 * Nozzle_Init — 喷头初始化为停止状态
 */
void Nozzle_Init(void)
{
    Nozzle_Stop();
}


/**
 * Nozzle_Stop — 输出电调最低端脉宽 (1050us)
 * 说明: 本机硬件以 1050us 作为停止位, 与 1050~1950us 的有效范围一致.
 */
void Nozzle_Stop(void)
{
    g_NozzlePWM_us = NOZZLE_PWM_STOP_US;
    PWM_SetCompare2(NOZZLE_PWM_STOP_US);
}


/**
 * Nozzle_SetPWM_us — 设置有效范围内的 PWM (自动限幅)
 */
void Nozzle_SetPWM_us(uint16_t pwm_us)
{
    g_NozzlePWM_us = Nozzle_ClampPWM((int32_t)pwm_us);
    PWM_SetCompare2(g_NozzlePWM_us);
}


/**
 * Nozzle_AddPWM — 在当前 PWM 基础上增量 (自动限幅)
 * 如果当前处于停止状态, 正向调节从 1050us 开始; 负向调节保持停止.
 */
void Nozzle_AddPWM(int16_t delta_us)
{
    int32_t temp;

    if ((g_NozzlePWM_us <= NOZZLE_PWM_STOP_US) && (delta_us <= 0))
        return;

    temp = (int32_t)g_NozzlePWM_us + (int32_t)delta_us;
    g_NozzlePWM_us = Nozzle_ClampPWM(temp);
    PWM_SetCompare2(g_NozzlePWM_us);
}


uint16_t Nozzle_GetPWM_us(void)
{
    return g_NozzlePWM_us;
}


/**
 * Nozzle_GetThrottle_x100 — 油门百分比 × 100
 * 映射: 1050us→0%, 1950us→100%
 * 返回范围: 0 ~ 10000
 */
uint16_t Nozzle_GetThrottle_x100(void)
{
    uint32_t value;

    if (g_NozzlePWM_us <= NOZZLE_MIN_US) return 0;
    if (g_NozzlePWM_us >= NOZZLE_MAX_US) return 10000;

    /* (1050 ~ 1950) → (0 ~ 10000) 线性映射 */
    value = (uint32_t)(g_NozzlePWM_us - NOZZLE_MIN_US) * 10000UL;
    value = (value + 450UL) / 900UL;
    return (uint16_t)value;
}


/**
 * Nozzle_PWMusToRPM — PWM → 估算转速 (rpm)
 * 公式: RPM = K * PWM + B
 */
float Nozzle_PWMusToRPM(uint16_t pwm_us)
{
    return NOZZLE_FIT_K * (float)pwm_us + NOZZLE_FIT_B;
}


/**
 * Nozzle_RPMToPWMus — 目标转速 → 所需 PWM
 * 反算: PWM = (RPM - B) / K
 * rpm <= 0 时返回停止脉宽.
 */
uint16_t Nozzle_RPMToPWMus(float rpm)
{
    float pwm_f;

    if (!(rpm > 0.0f))
        return NOZZLE_PWM_STOP_US;

    pwm_f = (rpm - NOZZLE_FIT_B) / NOZZLE_FIT_K;
    if (pwm_f < NOZZLE_MIN_US) pwm_f = NOZZLE_MIN_US;
    if (pwm_f > NOZZLE_MAX_US) pwm_f = NOZZLE_MAX_US;
    return (uint16_t)(pwm_f + 0.5f);
}


/**
 * Nozzle_SetRPM — 按转速设置 PWM; rpm<=0 时停止
 */
void Nozzle_SetRPM(float rpm)
{
    uint16_t pwm_us;

    if (!(rpm > 0.0f))
    {
        Nozzle_Stop();
        return;
    }

    pwm_us = Nozzle_RPMToPWMus(rpm);
    Nozzle_SetPWM_us(pwm_us);
}


/**
 * Nozzle_GetEstimatedRPM — 根据当前 PWM 估算转速
 */
int32_t Nozzle_GetEstimatedRPM(void)
{
    float rpm_f;

    rpm_f = Nozzle_PWMusToRPM(g_NozzlePWM_us);
    if (rpm_f < 0.0f) rpm_f = 0.0f;

    return Nozzle_RoundFloatToInt(rpm_f);
}
