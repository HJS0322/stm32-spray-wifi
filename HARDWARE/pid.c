/**
 * pid.c — PID 控制器
 * ===================
 * 位置式 PID:
 *   P_out = Kp * error
 *   I_out = ∑ (Ki * error * dt)   (带积分限幅 + 条件积分抗饱和)
 *   D_out = Kd * (error - prev_error) / dt
 *   Out   = P_out + I_out + D_out  (带输出限幅)
 *
 * 抗饱和说明:
 *   输出已经饱和, 且误差还在往饱和方向推时, 本周期不再累加积分;
 *   误差反向时允许积分退出饱和, 避免普通限幅造成的积分回退过慢.
 */

#include "PID.h"


/**
 * PID_Init — 设置 PID 参数并清零内部状态
 */
void PID_Init(PID_TypeDef *pid,
              float kp, float ki, float kd,
              float ts,
              float out_min, float out_max,
              float int_min, float int_max)
{
    if (pid == 0) return;

    pid->Kp = kp;
    pid->Ki = ki;
    pid->Kd = kd;
    pid->Ts = ts;

    pid->Integral = 0.0f;
    pid->PrevError = 0.0f;

    pid->OutMin = out_min;
    pid->OutMax = out_max;

    pid->IntMin = int_min;
    pid->IntMax = int_max;
}


/**
 * PID_Reset — 清零积分和误差历史
 * 切换目标值/模式时调用, 防止积分饱和造成过冲
 */
void PID_Reset(PID_TypeDef *pid)
{
    if (pid == 0) return;

    pid->Integral = 0.0f;
    pid->PrevError = 0.0f;
}


/**
 * PID_CalcWithDt — 用实际采样间隔计算一次 PID 输出
 * @param setpoint  设定值 (目标)
 * @param feedback  反馈值 (实际测量)
 * @param dt        本次与上次计算的间隔 (秒), <=0 时使用 pid->Ts
 * @return          控制输出
 */
float PID_CalcWithDt(PID_TypeDef *pid, float setpoint, float feedback, float dt)
{
    float error;
    float p_out;
    float d_out;
    float out;
    float integral_new;

    if (pid == 0) return 0.0f;

    /* ① 采样间隔保护: 主循环被其他任务拖慢时也不能用错误的时间积分 */
    if (dt <= 0.0f) dt = pid->Ts;
    if (dt <= 0.0f) dt = 1.0f;
    if (dt > 10.0f) dt = 10.0f;

    /* ② 计算误差 */
    error = setpoint - feedback;

    /* ③ 比例项 */
    p_out = pid->Kp * error;

    /* ④ 积分项 (先累加, 再做积分限幅) */
    integral_new = pid->Integral + pid->Ki * error * dt;
    if (integral_new > pid->IntMax) integral_new = pid->IntMax;
    if (integral_new < pid->IntMin) integral_new = pid->IntMin;

    /* ⑤ 微分项 (差分近似) */
    d_out = pid->Kd * (error - pid->PrevError) / dt;

    /* ⑥ 合并输出 */
    out = p_out + integral_new + d_out;

    /* ⑦ 输出限幅 + 条件积分抗饱和
     *    输出顶到上限且误差为正: 不再往上积分;
     *    输出顶到下限且误差为负: 不再往下积分;
     *    误差反向时保留新积分, 让控制器能退出饱和. */
    if (out > pid->OutMax)
    {
        out = pid->OutMax;
        if (error > 0.0f) integral_new = pid->Integral;
    }
    else if (out < pid->OutMin)
    {
        out = pid->OutMin;
        if (error < 0.0f) integral_new = pid->Integral;
    }

    pid->Integral = integral_new;

    /* ⑧ 保存误差, 供下次微分使用 */
    pid->PrevError = error;

    return out;
}


/**
 * PID_Calc — 使用结构体内固定 Ts 的兼容接口
 */
float PID_Calc(PID_TypeDef *pid, float setpoint, float feedback)
{
    if (pid == 0) return 0.0f;
    return PID_CalcWithDt(pid, setpoint, feedback, pid->Ts);
}
