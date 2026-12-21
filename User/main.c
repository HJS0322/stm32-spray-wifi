#include "stm32f10x.h"
#include "Delay.h"
#include "Serial.h"
#include "PWM.h"
#include "FlowSensor.h"
#include "PID.h"
#include "Key.h"
#include "Nozzle.h"
#include "Fan.h"
#include "WIFI.h"

#include <string.h>
#include <stdlib.h>
#include <ctype.h>
#include <stdio.h>
#include <stdarg.h>

/**************************************************
 *                水泵参数
 **************************************************/
#define PUMP_PWM_MIN_US            1050        /* PWM 最小值 (us), 电调最低端/停止位 */
#define PUMP_PWM_MAX_US            1950        /* PWM 最大值 (us) */
#define PUMP_PWM_STOP_US           1050        /* 停止脉宽 (us): 本机电调有效范围下限 */

#define PUMP_PID_TS_S              1.0f        /* PID 默认采样周期 (s) */
#define PUMP_FLOW_MAX_X100         10000       /* 流量目标上限 (100.00 L/min), 防止 uint16 溢出 */

static float g_PID_Kp = 60.0f;                 /* PID 比例系数 */
static float g_PID_Ki = 2.0f;                  /* PID 积分系数 */
static float g_PID_Kd = 0.0f;                  /* PID 微分系数 */

#define PUMP_PID_OUT_MIN          (-250.0f)    /* PID 输出下限 */
#define PUMP_PID_OUT_MAX          (250.0f)     /* PID 输出上限 */

#define PUMP_PID_INT_MIN          (-150.0f)    /* PID 积分限幅下限 */
#define PUMP_PID_INT_MAX          (150.0f)     /* PID 积分限幅上限 */

#define PUMP_SKIP_PID_SAMPLES      2           /* PID 启动时跳过的样本数 */

/**************************************************
 *                喷头参数
 **************************************************/
#define NOZZLE_SMALL_STEP_US       10          /* 按键微调步长 (us) */
#define NOZZLE_BIG_STEP_US         50          /* 按键粗调步长 (us) */

/**************************************************
 *                命令与打印缓冲区
 **************************************************/
#define APP_CMD_BUF_SIZE           64          /* 每条命令的缓冲区字节数，含结尾的 '\0' */
#define APP_PRINT_BUF_SIZE         300         /* App_Printf 缓冲区大小 */

typedef enum
{
    PUMP_MODE_OPEN = 0,                        /* 开环模式: 直接用公式 PWM */
    PUMP_MODE_PID  = 1                         /* PID 模式: 前馈 + PID 补偿 */
} PumpMode_t;

/**************************************************
 *                全局变量
 **************************************************/
static PumpMode_t   g_PumpMode = PUMP_MODE_OPEN;
static PID_TypeDef  g_PumpPID;                 /* PID 控制器实例 */

/* ---- 水泵状态 ---- */
static uint16_t g_PumpTargetFlow_x100 = 0;     /* 目标流量 x100 (如 350 = 3.50 L/min) */
static uint16_t g_PumpPWM_us          = PUMP_PWM_MIN_US;
static float    g_PumpLastFFPWM_f     = 0.0f;  /* 最近一次前馈 PWM */
static float    g_PumpLastPIDOut      = 0.0f;  /* 最近一次 PID 输出 */
static uint8_t  g_PumpSkipPIDCount    = PUMP_SKIP_PID_SAMPLES;

/* ---- 流量传感器缓存 ---- */
static float    g_LastActualFlow      = 0.0f;  /* 最近一次实际流量 (L/min) */
static uint32_t g_LastPulseCount      = 0;     /* 最近一次脉冲计数 */

/* ---- 喷头按键步长 ---- */
static uint16_t g_SmallStep_us = NOZZLE_SMALL_STEP_US;
static uint16_t g_BigStep_us   = NOZZLE_BIG_STEP_US;
static int32_t  g_NozzleTargetRPM = 0;

/* ---- 风机 ---- */
static uint16_t g_FanLastRun_us = 1500;        /* FAN=ON 时恢复的油门 (默认 1500us) */

static uint32_t g_SaveIndex = 0;               /* 数据点记录序号 */

/* ---- 流量校准系数 ----
 * 公式: Q = Cal_A * PWM - Cal_B
 * 即:   PWM = (Q + Cal_B) / Cal_A
 * 默认值通过水泵实测数据拟合得到
 * 可通过 CAL_A= / CAL_B= 指令在线修改
 */
static float    g_FlowCalA      = 0.006696f;
static float    g_FlowCalB      = 6.852f;

/* ---- 喷雾定时 ---- */
static int32_t  g_SprayTimer_ms  = 0;          /* 喷雾倒计时 (ms) */
static uint8_t  g_SprayActive    = 0;          /* 喷雾计时是否激活 */
static uint16_t g_SprayPWM_us    = 0;          /* 喷雾时的 PWM 值 (也用于恢复上次喷雾) */
static uint8_t  g_SprayContinuous = 0;         /* 持续喷雾模式 (不计时) */
static uint8_t  g_SprayStopPump  = 0;          /* 1=本次喷雾由 RUN 启动, 结束时也要停泵 */
static uint32_t g_SprayStartTick  = 0;         /* 喷雾开始时的 SysTick (精确计时) */

/* ---- 流量采样间隔 ---- */
static uint32_t g_LastFlowTick = 0;            /* 上一次流量样本的 SysTick */

/* ---- 格式化输出缓冲区 (静态分配, 避免占用本就很小的栈) ---- */
static char g_AppPrintBuf[APP_PRINT_BUF_SIZE];


/**************************************************
 * 函数: App_Printf
 * 说明: 同时输出到 USB 串口 (USART1) 和 WiFi (ESP8266)
 **************************************************/
static void App_Printf(const char *format, ...)
{
    va_list args;

    va_start(args, format);
    vsnprintf(g_AppPrintBuf, sizeof(g_AppPrintBuf), format, args);
    va_end(args);

    Serial_SendString(g_AppPrintBuf);
    WIFI_SendString(g_AppPrintBuf);             /* 非阻塞: 只入发送队列 */
}


/**************************************************
 * 函数: MakeSourceName
 * 说明: 生成来源标识, 如 "SERIAL_SET_FLOW" / "WIFI_PLOG"
 **************************************************/
static const char* MakeSourceName(const char *from, const char *action)
{
    static char src[40];
    snprintf(src, sizeof(src), "%s_%s", from, action);
    return src;
}


/**************************************************
 * 函数: String_ToUpper
 * 说明: 字符串原地转大写
 **************************************************/
static void String_ToUpper(char *str)
{
    while (*str != '\0')
    {
        *str = (char)toupper((unsigned char)(*str));
        str++;
    }
}


/**************************************************
 * 函数: Float_RoundToInt
 * 说明: float 四舍五入到 int
 **************************************************/
static int Float_RoundToInt(float x)
{
    if (x >= 0.0f)
        return (int)(x + 0.5f);
    else
        return (int)(x - 0.5f);
}


/**************************************************
 * 函数: Pump_Flow_x100_To_PWMFloat
 * 说明: 目标流量 -> PWM(float)
 * 公式: Q = Cal_A * PWM - Cal_B
 *       PWM = (Q + Cal_B) / Cal_A
 **************************************************/
static float Pump_Flow_x100_To_PWMFloat(uint16_t flow_x100)
{
    float q_lmin;
    q_lmin = flow_x100 / 100.0f;               /* x100 → 实际 L/min */
    return (q_lmin + g_FlowCalB) / g_FlowCalA;
}


/**************************************************
 * 函数: Pump_ClampPWM_FloatToUint
 * 说明: 水泵 PWM 限幅, 转为 uint16_t
 **************************************************/
static uint16_t Pump_ClampPWM_FloatToUint(float pwm_f)
{
    if (pwm_f < PUMP_PWM_MIN_US) pwm_f = PUMP_PWM_MIN_US;
    if (pwm_f > PUMP_PWM_MAX_US) pwm_f = PUMP_PWM_MAX_US;
    return (uint16_t)(pwm_f + 0.5f);
}


/**************************************************
 * 函数: Pump_ModeToString
 * 说明: 控制模式转字符串 "OPEN" / "PID"
 **************************************************/
static const char* Pump_ModeToString(PumpMode_t mode)
{
    return (mode == PUMP_MODE_PID) ? "PID" : "OPEN";
}


/**************************************************
 * 函数: Pump_SetPWM_us
 * 说明: 写入水泵 PWM 值 (直接设置定时器占空比)
 **************************************************/
static void Pump_SetPWM_us(uint16_t pwm_us)
{
    g_PumpPWM_us = pwm_us;
    PWM_SetCompare1(g_PumpPWM_us);
}


/**************************************************
 * 函数: Pump_Stop
 * 说明: 输出电调最低端脉宽 (1050us), 本机硬件以此作为停止位
 **************************************************/
static void Pump_Stop(void)
{
    g_PumpLastFFPWM_f = (float)PUMP_PWM_STOP_US;
    g_PumpLastPIDOut  = 0.0f;
    Pump_SetPWM_us(PUMP_PWM_STOP_US);
}


/**************************************************
 * 函数: Pump_ApplyOpenLoop
 * 说明: 开环控制, 直接用公式算 PWM 输出
 *       target=0 时输出电调最低端 1050us
 **************************************************/
static void Pump_ApplyOpenLoop(uint16_t target_x100)
{
    float ff_pwm_f;

    g_PumpTargetFlow_x100 = target_x100;

    if (target_x100 == 0)
    {
        Pump_Stop();
        return;
    }

    ff_pwm_f = Pump_Flow_x100_To_PWMFloat(target_x100);

    g_PumpLastFFPWM_f = ff_pwm_f;
    g_PumpLastPIDOut  = 0.0f;

    Pump_SetPWM_us(Pump_ClampPWM_FloatToUint(ff_pwm_f));
}


/**************************************************
 * 函数: Pump_ApplyPID
 * 说明: PID 控制 = 前馈 PWM + PID 补偿输出
 *       dt 使用实际流量采样间隔, 避免主循环被拖慢时积分/微分算错
 **************************************************/
static void Pump_ApplyPID(uint16_t target_x100, float actual_flow, float dt)
{
    float target_lmin;
    float ff_pwm_f;                             /* 前馈 PWM */
    float pid_out;                              /* PID 补偿量 */
    float pwm_cmd_f;                            /* 最终 PWM 指令 */

    g_PumpTargetFlow_x100 = target_x100;

    if (target_x100 == 0)
    {
        PID_Reset(&g_PumpPID);
        Pump_Stop();
        return;
    }

    target_lmin = target_x100 / 100.0f;

    ff_pwm_f = Pump_Flow_x100_To_PWMFloat(target_x100);
    pid_out  = PID_CalcWithDt(&g_PumpPID, target_lmin, actual_flow, dt);

    pwm_cmd_f = ff_pwm_f + pid_out;

    g_PumpLastFFPWM_f = ff_pwm_f;
    g_PumpLastPIDOut  = pid_out;

    Pump_SetPWM_us(Pump_ClampPWM_FloatToUint(pwm_cmd_f));
}


/**************************************************
 * 函数: PrintPumpState
 * 说明: 输出水泵完整状态 (CSV 格式)
 * 输出: PUMP,src=xxx,MODE=xxx,SET=x.xx,ACT=x.xx,
 *       FF=xxx,PID=xxx,PWM=xxx,PULSE=xxx,
 *       CAL_A=x.xxxxxx,CAL_B=x.xxx,KP=x.x,KI=x.x,KD=x.x
 **************************************************/
static void PrintPumpState(const char *src)
{
    int act_x100;
    act_x100 = Float_RoundToInt(g_LastActualFlow * 100.0f);

    App_Printf("PUMP,src=%s,MODE=%s,SET=%d.%02d,ACT=%d.%02d,"
               "FF=%d,PID=%d,PWM=%d,PULSE=%lu,"
               "CAL_A=%.6f,CAL_B=%.3f,KP=%.1f,KI=%.1f,KD=%.1f\r\n",
               src,
               Pump_ModeToString(g_PumpMode),
               g_PumpTargetFlow_x100 / 100, g_PumpTargetFlow_x100 % 100,
               act_x100 / 100, act_x100 % 100,
               Float_RoundToInt(g_PumpLastFFPWM_f),
               Float_RoundToInt(g_PumpLastPIDOut),
               g_PumpPWM_us,
               g_LastPulseCount,
               g_FlowCalA, g_FlowCalB,
               g_PID_Kp, g_PID_Ki, g_PID_Kd);
}


/**************************************************
 * 函数: PrintNozzleState
 * 说明: 输出喷头完整状态 (CSV 格式)
 **************************************************/
static void PrintNozzleState(const char *src)
{
    uint16_t pwm_us       = Nozzle_GetPWM_us();
    uint16_t throttle_x100 = Nozzle_GetThrottle_x100();
    int32_t  est_rpm      = Nozzle_GetEstimatedRPM();

    App_Printf("NOZZLE,src=%s,TARGET_RPM=%ld,PWM_US=%d,"
               "THROTTLE=%d.%02d%%,EST_RPM=%ld\r\n",
               src,
               (long)g_NozzleTargetRPM,
               pwm_us,
               throttle_x100 / 100, throttle_x100 % 100,
               (long)est_rpm);
}


/**************************************************
 * 函数: PrintFanState
 * 说明: 输出风机状态 (CSV 格式)
 **************************************************/
static void PrintFanState(const char *src)
{
    uint16_t pwm_us    = Fan_GetPWM_us();
    uint16_t target_us = Fan_GetTargetPWM_us();
    uint16_t pct_x100  = Fan_GetPercent_x100();
    const char *state;

    if (!Fan_IsArmed())
        state = "ARMING";
    else if (pwm_us <= FAN_PWM_STOP_US)
        state = "STOP";
    else if (pwm_us != target_us)
        state = "RAMP";
    else
        state = "RUN";

    App_Printf("FAN,src=%s,PWM=%d,TARGET=%d,PERCENT=%d.%02d%%,STATE=%s\r\n",
               src,
               pwm_us,
               target_us,
               pct_x100 / 100, pct_x100 % 100,
               state);
}


/**************************************************
 * 函数: PrintSavePoint
 * 说明: 记录一条综合数据点 (含水泵+喷头+风机状态)
 **************************************************/
static void PrintSavePoint(const char *src)
{
    uint16_t nozzle_pwm_us;
    uint16_t throttle_x100;
    int32_t  nozzle_est_rpm;
    int      act_x100;

    g_SaveIndex++;

    nozzle_pwm_us  = Nozzle_GetPWM_us();
    throttle_x100  = Nozzle_GetThrottle_x100();
    nozzle_est_rpm = Nozzle_GetEstimatedRPM();
    act_x100       = Float_RoundToInt(g_LastActualFlow * 100.0f);

    App_Printf("POINT,%lu,SRC=%s,"
               "FLOW_SET=%d.%02d,FLOW_ACT=%d.%02d,PUMP_MODE=%s,PUMP_PWM=%d,"
               "NOZZLE_TARGET_RPM=%ld,NOZZLE_PWM=%d,"
               "NOZZLE_THR=%d.%02d%%,NOZZLE_EST_RPM=%ld,"
               "FAN_PWM=%d,FAN_TARGET=%d\r\n",
               g_SaveIndex,
               src,
               g_PumpTargetFlow_x100 / 100, g_PumpTargetFlow_x100 % 100,
               act_x100 / 100, act_x100 % 100,
               Pump_ModeToString(g_PumpMode),
               g_PumpPWM_us,
               (long)g_NozzleTargetRPM,
               nozzle_pwm_us,
               throttle_x100 / 100, throttle_x100 % 100,
               (long)nozzle_est_rpm,
               Fan_GetPWM_us(),
               Fan_GetTargetPWM_us());
}


/**************************************************
 * 函数: ProcessKeyEvent
 * 说明: 板载按键调节喷头, 自动记录数据点
 *       KEY1=微调+  KEY2=微调-  KEY3=粗调+  KEY4=归零
 **************************************************/
static void ProcessKeyEvent(uint8_t key_num)
{
    switch (key_num)
    {
        case KEY_1:
            Nozzle_AddPWM((int16_t)g_SmallStep_us);
            g_NozzleTargetRPM = Nozzle_GetEstimatedRPM();
            if (g_SprayActive) g_SprayPWM_us = Nozzle_GetPWM_us();
            PrintSavePoint("KEY1");
            break;

        case KEY_2:
            Nozzle_AddPWM(-(int16_t)g_SmallStep_us);
            g_NozzleTargetRPM = Nozzle_GetEstimatedRPM();
            if (g_SprayActive) g_SprayPWM_us = Nozzle_GetPWM_us();
            PrintSavePoint("KEY2");
            break;

        case KEY_3:
            Nozzle_AddPWM((int16_t)g_BigStep_us);
            g_NozzleTargetRPM = Nozzle_GetEstimatedRPM();
            if (g_SprayActive) g_SprayPWM_us = Nozzle_GetPWM_us();
            PrintSavePoint("KEY3");
            break;

        case KEY_4:
            Nozzle_Stop();
            g_NozzleTargetRPM = 0;
            PrintSavePoint("KEY4");
            break;

        default:
            break;
    }
}


/**************************************************
 * 函数: ProcessCommand
 * 说明: 处理来自 USB 串口或 WiFi 的文本指令
 *       所有指令不区分大小写
 **************************************************/
static void ProcessCommand(char *cmd, const char *from)
{
    int value;

    String_ToUpper(cmd);                        /* 统一转大写, 大小写不敏感 */

    /* ====== 帮助 ====== */
    if (strcmp(cmd, "HELP") == 0)
    {
        App_Printf("===== COMMAND LIST =====\r\n");
        App_Printf("FLOW=350       -> pump target flow = 3.50 L/min\r\n");
        App_Printf("MODE=OPEN      -> pump open loop\r\n");
        App_Printf("MODE=PID       -> pump pid mode\r\n");
        App_Printf("PLOG           -> print pump status\r\n");
        App_Printf("RPM=8000       -> nozzle target rpm\r\n");
        App_Printf("NZ=1500        -> nozzle pwm us\r\n");
        App_Printf("NLOG           -> print nozzle status\r\n");
        App_Printf("SAVE           -> save one combined point\r\n");
        App_Printf("CLEAR          -> clear save index\r\n");
        App_Printf("STOPALL        -> stop pump, nozzle and fan\r\n");
        App_Printf("FAN=1500       -> fan pwm 1500us (1100~1940)\r\n");
        App_Printf("FANP=50        -> fan throttle 50%%\r\n");
        App_Printf("FAN=ON / OFF   -> resume last fan pwm / ramp stop\r\n");
        App_Printf("FLOG           -> print fan status\r\n");
        App_Printf("SPRAY=5        -> nozzle 5s (current/last pwm)\r\n");
        App_Printf("SPRAY=1500,10  -> nozzle at 1500us for 10s\r\n");
        App_Printf("SPRAY=ON       -> continuous nozzle spray\r\n");
        App_Printf("SPRAY=OFF      -> stop nozzle; RUN also stops pump\r\n");
        App_Printf("RUN=300,8000,5 -> combo: flow=3.00,rpm=8000,spray 5s\r\n");
        App_Printf("RUN=300,8000,ON-> combo: flow=3.00,rpm=8000,continuous\r\n");
        App_Printf("KP=60          -> set PID Kp\r\n");
        App_Printf("KI=2           -> set PID Ki\r\n");
        App_Printf("KD=0           -> set PID Kd\r\n");
        App_Printf("CAL_A=0.006696 -> set flow calibration A\r\n");
        App_Printf("CAL_B=6.852    -> set flow calibration B\r\n");
        App_Printf("STEP=10        -> key small step for nozzle\r\n");
        App_Printf("BIGSTEP=50     -> key big step for nozzle\r\n");
        return;
    }

    /* ====== 流量控制 (单位: x100, 即 350 = 3.50 L/min) ====== */
    if (strncmp(cmd, "FLOW=", 5) == 0)
    {
        value = atoi(&cmd[5]);
        if (value < 0) value = 0;
        if (value > PUMP_FLOW_MAX_X100) value = PUMP_FLOW_MAX_X100;
        g_PumpTargetFlow_x100 = (uint16_t)value;

        PID_Reset(&g_PumpPID);
        g_PumpSkipPIDCount = PUMP_SKIP_PID_SAMPLES;

        if (g_PumpTargetFlow_x100 == 0)
            Pump_Stop();
        else
            Pump_ApplyOpenLoop(g_PumpTargetFlow_x100);
        PrintPumpState(MakeSourceName(from, "SET_FLOW"));
        return;
    }

    /* ====== 控制模式 ====== */
    if (strcmp(cmd, "MODE=OPEN") == 0)
    {
        g_PumpMode = PUMP_MODE_OPEN;
        PID_Reset(&g_PumpPID);
        g_PumpSkipPIDCount = PUMP_SKIP_PID_SAMPLES;
        if (g_PumpTargetFlow_x100 == 0)
            Pump_Stop();
        else
            Pump_ApplyOpenLoop(g_PumpTargetFlow_x100);
        PrintPumpState(MakeSourceName(from, "SET_MODE_OPEN"));
        return;
    }

    if (strcmp(cmd, "MODE=PID") == 0)
    {
        g_PumpMode = PUMP_MODE_PID;
        PID_Reset(&g_PumpPID);
        g_PumpSkipPIDCount = PUMP_SKIP_PID_SAMPLES;
        if (g_PumpTargetFlow_x100 == 0)
            Pump_Stop();
        else
            Pump_ApplyOpenLoop(g_PumpTargetFlow_x100);
        PrintPumpState(MakeSourceName(from, "SET_MODE_PID"));
        return;
    }

    /* ====== 打印水泵状态 ====== */
    if (strcmp(cmd, "PLOG") == 0)
    {
        PrintPumpState(MakeSourceName(from, "PLOG"));
        return;
    }

    /* ====== 喷头转速 (RPM) ====== */
    if (strncmp(cmd, "RPM=", 4) == 0)
    {
        value = atoi(&cmd[4]);
        if (value < 0) value = 0;
        if (value > 60000) value = 60000;
        g_NozzleTargetRPM = value;
        if (value == 0)
            Nozzle_Stop();
        else
            Nozzle_SetRPM((float)value);
        PrintNozzleState(MakeSourceName(from, "SET_RPM"));
        return;
    }

    /* ====== 喷头 PWM 直接设置 ====== */
    if (strncmp(cmd, "NZ=", 3) == 0)
    {
        value = atoi(&cmd[3]);
        if (value <= (int)NOZZLE_PWM_STOP_US)
            Nozzle_Stop();
        else
            Nozzle_SetPWM_us((uint16_t)value);
        g_NozzleTargetRPM = Nozzle_GetEstimatedRPM();
        PrintNozzleState(MakeSourceName(from, "SET_NZ"));
        return;
    }

    /* ====== 打印喷头状态 ====== */
    if (strcmp(cmd, "NLOG") == 0)
    {
        PrintNozzleState(MakeSourceName(from, "NLOG"));
        return;
    }

    /* ====== 记录数据点 ====== */
    if (strcmp(cmd, "SAVE") == 0)
    {
        PrintSavePoint(MakeSourceName(from, "SAVE"));
        return;
    }

    /* ====== 清零记录序号 ====== */
    if (strcmp(cmd, "CLEAR") == 0)
    {
        g_SaveIndex = 0;
        App_Printf("SAVE_INDEX_CLEARED,src=%s\r\n", from);
        return;
    }

    /* ====== 紧急停止 ====== */
    if (strcmp(cmd, "STOPALL") == 0)
    {
        /* 水泵真正停止 */
        g_PumpTargetFlow_x100 = 0;
        PID_Reset(&g_PumpPID);
        g_PumpSkipPIDCount = PUMP_SKIP_PID_SAMPLES;
        Pump_Stop();

        /* 喷头真正停止 */
        Nozzle_Stop();
        g_NozzleTargetRPM = 0;

        /* 风机立即回最低油门 */
        Fan_EmergencyStop();

        /* 停止喷雾 */
        g_SprayActive      = 0;
        g_SprayTimer_ms    = 0;
        g_SprayContinuous  = 0;
        g_SprayStopPump    = 0;

        PrintSavePoint(MakeSourceName(from, "STOPALL"));
        PrintFanState(MakeSourceName(from, "STOPALL"));
        return;
    }

    /* ====== 按键步长设置 ====== */
    if (strncmp(cmd, "STEP=", 5) == 0)
    {
        value = atoi(&cmd[5]);
        if (value <= 0)
        {
            App_Printf("ERR,STEP_INVALID,src=%s\r\n", from);
            return;
        }
        if (value > 1000) value = 1000;
        g_SmallStep_us = (uint16_t)value;
        App_Printf("STEP_SMALL=%d,src=%s\r\n", g_SmallStep_us, from);
        return;
    }

    if (strncmp(cmd, "BIGSTEP=", 8) == 0)
    {
        value = atoi(&cmd[8]);
        if (value <= 0)
        {
            App_Printf("ERR,BIGSTEP_INVALID,src=%s\r\n", from);
            return;
        }
        if (value > 1000) value = 1000;
        g_BigStep_us = (uint16_t)value;
        App_Printf("STEP_BIG=%d,src=%s\r\n", g_BigStep_us, from);
        return;
    }

    /* ====== 涵道风机控制 ======
     * FAN=1500       直接设置油门脉宽 (1100~1940us, 1100=停止)
     * FANP=50        按百分比设置 (0~100%)
     * FAN=ON / OFF   恢复上次油门 / 缓降到停止
     * FLOG           打印风机状态
     */
    if (strncmp(cmd, "FAN=", 4) == 0)
    {
        char *arg = &cmd[4];

        if ((strcmp(arg, "OFF") == 0) || (strcmp(arg, "STOP") == 0))
        {
            Fan_Stop();
            PrintFanState(MakeSourceName(from, "FAN_OFF"));
            return;
        }

        if (strcmp(arg, "ON") == 0)
        {
            if (!Fan_IsArmed())
            {
                App_Printf("ERR,FAN_NOT_ARMED,src=%s\r\n", from);
                return;
            }
            Fan_SetPWM_us(g_FanLastRun_us);
            PrintFanState(MakeSourceName(from, "FAN_ON"));
            return;
        }

        value = atoi(arg);
        if (value <= 0)
        {
            Fan_Stop();
            PrintFanState(MakeSourceName(from, "FAN_STOP"));
            return;
        }

        if (value < FAN_PWM_MIN_US) value = FAN_PWM_MIN_US;
        if (value > FAN_PWM_MAX_US) value = FAN_PWM_MAX_US;

        if (!Fan_IsArmed())
        {
            App_Printf("ERR,FAN_NOT_ARMED,src=%s\r\n", from);
            return;
        }

        Fan_SetPWM_us((uint16_t)value);
        if (value > FAN_PWM_MIN_US)
            g_FanLastRun_us = (uint16_t)value;
        PrintFanState(MakeSourceName(from, "SET_FAN"));
        return;
    }

    if (strncmp(cmd, "FANP=", 5) == 0)
    {
        value = atoi(&cmd[5]);
        if (value < 0) value = 0;
        if (value > 100) value = 100;

        if (value == 0)
        {
            Fan_Stop();
            PrintFanState(MakeSourceName(from, "FAN_OFF"));
            return;
        }

        if (!Fan_IsArmed())
        {
            App_Printf("ERR,FAN_NOT_ARMED,src=%s\r\n", from);
            return;
        }

        Fan_SetPercent((uint8_t)value);
        if (Fan_GetTargetPWM_us() > FAN_PWM_MIN_US)
            g_FanLastRun_us = Fan_GetTargetPWM_us();
        PrintFanState(MakeSourceName(from, "SET_FANP"));
        return;
    }

    if (strcmp(cmd, "FLOG") == 0)
    {
        PrintFanState(MakeSourceName(from, "FLOG"));
        return;
    }

    /* ====== 一键运行 (组合指令, 原子化执行) ======
     * RUN=流量,转速,秒数  → 先开喷头, 再开水泵, 定时喷雾
     * 例: RUN=300,8000,5  → 流量3.00, 转速8000, 喷5秒
     *     RUN=300,8000,ON → 流量3.00, 转速8000, 持续喷
     * 此指令保证喷头先启动, 水泵后启动, 避免只开一个的问题
     */
    if (strncmp(cmd, "RUN=", 4) == 0)
    {
        int run_flow, run_rpm, run_sec, run_continuous;
        char *p1, *p2;

        p1 = strchr(&cmd[4], ',');
        if (p1 == NULL)
        {
            App_Printf("ERR,RUN_FORMAT,src=%s,use RUN=flow,rpm,time\r\n", from);
            return;
        }
        *p1 = '\0';
        run_flow = atoi(&cmd[4]);

        p2 = strchr(p1 + 1, ',');
        if (p2 == NULL)
        {
            App_Printf("ERR,RUN_FORMAT,src=%s,use RUN=flow,rpm,time\r\n", from);
            return;
        }
        *p2 = '\0';
        run_rpm = atoi(p1 + 1);

        String_ToUpper(p2 + 1);
        if (strcmp(p2 + 1, "ON") == 0 || strcmp(p2 + 1, "CONT") == 0)
        {
            run_continuous = 1;
            run_sec = 0;
        }
        else
        {
            run_continuous = 0;
            run_sec = atoi(p2 + 1);
            if (run_sec <= 0)
            {
                App_Printf("ERR,RUN_TIME_INVALID,src=%s\r\n", from);
                return;
            }
        }

        if (run_flow < 0) run_flow = 0;
        if (run_flow > PUMP_FLOW_MAX_X100) run_flow = PUMP_FLOW_MAX_X100;
        if (run_rpm < 0) run_rpm = 0;
        if (run_rpm > 60000) run_rpm = 60000;
        if (run_sec > 86400) run_sec = 86400;

        /* ---- ① 先发喷头信号 ---- */
        g_NozzleTargetRPM = run_rpm;
        if (run_rpm == 0)
            Nozzle_Stop();
        else
            Nozzle_SetRPM((float)run_rpm);

        /* ---- ② 喷雾状态: RUN 启动的喷雾, 结束时连泵一起停 ---- */
        g_SprayActive     = 1;
        g_SprayContinuous = (uint8_t)run_continuous;
        g_SprayPWM_us     = Nozzle_GetPWM_us();
        g_SprayStartTick  = g_msTicks;           /* 记录开始时刻 */
        g_SprayStopPump   = 1;

        if (run_continuous)
            g_SprayTimer_ms = 0;
        else
            g_SprayTimer_ms = (int32_t)run_sec * 1000;

        /* ---- ③ 再发水泵信号 ---- */
        g_PumpTargetFlow_x100 = (uint16_t)run_flow;
        PID_Reset(&g_PumpPID);
        g_PumpSkipPIDCount = PUMP_SKIP_PID_SAMPLES;

        if (run_flow == 0)
            Pump_Stop();
        else
            Pump_ApplyOpenLoop(g_PumpTargetFlow_x100);

        if (run_continuous)
        {
            App_Printf("RUN,START,FLOW=%d.%02d,RPM=%d,CONTINUOUS,src=%s\r\n",
                       run_flow / 100, run_flow % 100, run_rpm, from);
        }
        else
        {
            App_Printf("RUN,START,FLOW=%d.%02d,RPM=%d,TIME=%ds,src=%s\r\n",
                       run_flow / 100, run_flow % 100, run_rpm, run_sec, from);
        }
        return;
    }

    /* ====== 喷雾控制 ======
     * SPRAY=秒数         → 用当前/上次 PWM 喷 N 秒 (只控制喷头)
     * SPRAY=PWM,秒数     → 用指定 PWM 喷 N 秒
     * SPRAY=ON / CONT    → 持续喷雾 (只控制喷头)
     * SPRAY=OFF / STOP   → 停止喷雾; 如果是 RUN 启动的喷雾, 连泵一起停
     */
    if (strncmp(cmd, "SPRAY=", 6) == 0)
    {
        int spray_sec = 0;
        int spray_pwm;
        int is_continuous = 0;
        char *comma;

        String_ToUpper(&cmd[6]);

        /* ---- 手动停止 ---- */
        if ((strcmp(&cmd[6], "OFF") == 0) || (strcmp(&cmd[6], "STOP") == 0))
        {
            uint8_t stop_pump = g_SprayStopPump;

            Nozzle_Stop();
            g_NozzleTargetRPM = 0;
            g_SprayActive     = 0;
            g_SprayContinuous = 0;
            g_SprayTimer_ms   = 0;
            g_SprayStopPump   = 0;

            if (stop_pump)
            {
                /* RUN 启动的喷雾: 一起停泵, 语义与定时到点一致 */
                g_PumpTargetFlow_x100 = 0;
                PID_Reset(&g_PumpPID);
                g_PumpSkipPIDCount = PUMP_SKIP_PID_SAMPLES;
                Pump_Stop();
                App_Printf("SPRAY,STOP,PUMP_OFF,src=%s\r\n", from);
            }
            else
            {
                App_Printf("SPRAY,STOP,src=%s\r\n", from);
            }
            return;
        }

        comma = strchr(&cmd[6], ',');

        if (comma != NULL)
        {
            *comma = '\0';                      /* 切断字符串, 前半部分是 PWM */
            spray_pwm = atoi(&cmd[6]);

            String_ToUpper(comma + 1);
            if ((strcmp(comma + 1, "ON") == 0) || (strcmp(comma + 1, "CONT") == 0))
            {
                is_continuous = 1;
                spray_sec = 0;
            }
            else
            {
                is_continuous = 0;
                spray_sec = atoi(comma + 1);
            }
        }
        else if ((strcmp(&cmd[6], "ON") == 0) || (strcmp(&cmd[6], "CONT") == 0))
        {
            /* 优先用当前 PWM; 当前处于停止/最低时恢复上次喷雾 PWM */
            spray_pwm = (int)Nozzle_GetPWM_us();
            if ((spray_pwm <= (int)NOZZLE_PWM_STOP_US) && (g_SprayPWM_us > NOZZLE_MIN_US))
                spray_pwm = (int)g_SprayPWM_us;

            is_continuous = 1;
            spray_sec = 0;
        }
        else
        {
            spray_pwm = (int)Nozzle_GetPWM_us();
            if ((spray_pwm <= (int)NOZZLE_PWM_STOP_US) && (g_SprayPWM_us > NOZZLE_MIN_US))
                spray_pwm = (int)g_SprayPWM_us;

            is_continuous = 0;
            spray_sec  = atoi(&cmd[6]);         /* 纯数字 = 秒数 */
        }

        if (!is_continuous && spray_sec <= 0)
        {
            App_Printf("ERR,SPRAY_TIME_INVALID,src=%s\r\n", from);
            return;
        }
        if (spray_sec > 86400) spray_sec = 86400;

        /* 限幅 */
        if (spray_pwm < (int)NOZZLE_MIN_US) spray_pwm = NOZZLE_MIN_US;
        if (spray_pwm > (int)NOZZLE_MAX_US) spray_pwm = NOZZLE_MAX_US;

        /* 启动喷雾 (只控制喷头; g_SprayStopPump=0 表示不拥有水泵) */
        Nozzle_SetPWM_us((uint16_t)spray_pwm);
        g_NozzleTargetRPM = Nozzle_GetEstimatedRPM();
        g_SprayActive     = 1;
        g_SprayContinuous = (uint8_t)is_continuous;
        g_SprayPWM_us     = (uint16_t)spray_pwm;
        g_SprayStartTick  = g_msTicks;           /* 记录开始时刻 */
        g_SprayStopPump   = 0;

        if (is_continuous)
        {
            g_SprayTimer_ms = 0;
            App_Printf("SPRAY,START,CONTINUOUS,PWM=%d,src=%s\r\n",
                       spray_pwm, from);
        }
        else
        {
            g_SprayTimer_ms = (int32_t)spray_sec * 1000;
            App_Printf("SPRAY,START,PWM=%d,TIME=%ds,src=%s\r\n",
                       spray_pwm, spray_sec, from);
        }
        return;
    }

    /* ====== PID 参数 (Kp / Ki / Kd) ====== */
    if (strncmp(cmd, "KP=", 3) == 0)
    {
        float val = (float)atof(&cmd[3]);
        if (!(val >= 0.0f)) val = 0.0f;
        g_PID_Kp = val;
        g_PumpPID.Kp = val;
        PID_Reset(&g_PumpPID);
        App_Printf("PID,KP=%.1f,src=%s\r\n", g_PID_Kp, from);
        return;
    }

    if (strncmp(cmd, "KI=", 3) == 0)
    {
        float val = (float)atof(&cmd[3]);
        if (!(val >= 0.0f)) val = 0.0f;
        g_PID_Ki = val;
        g_PumpPID.Ki = val;
        PID_Reset(&g_PumpPID);
        App_Printf("PID,KI=%.1f,src=%s\r\n", g_PID_Ki, from);
        return;
    }

    if (strncmp(cmd, "KD=", 3) == 0)
    {
        float val = (float)atof(&cmd[3]);
        if (!(val >= 0.0f)) val = 0.0f;
        g_PID_Kd = val;
        g_PumpPID.Kd = val;
        PID_Reset(&g_PumpPID);
        App_Printf("PID,KD=%.1f,src=%s\r\n", g_PID_Kd, from);
        return;
    }

    /* ====== 流量校准系数
     * 公式: Q = Cal_A * PWM - Cal_B
     * CAL_A: 斜率系数 (必须 > 0)
     * CAL_B: 截距 (可正可负)
     * 修改后立即用新参数重新计算 PWM
     */
    if (strncmp(cmd, "CAL_A=", 6) == 0)
    {
        float val = (float)atof(&cmd[6]);
        if (!(val > 0.0f))
        {
            App_Printf("ERR,CAL_A_INVALID,src=%s\r\n", from);
            return;
        }
        g_FlowCalA = val;
        PID_Reset(&g_PumpPID);
        g_PumpSkipPIDCount = PUMP_SKIP_PID_SAMPLES;
        if (g_PumpTargetFlow_x100 == 0)
            Pump_Stop();
        else
            Pump_ApplyOpenLoop(g_PumpTargetFlow_x100);
        App_Printf("CAL,A=%.6f,src=%s\r\n", g_FlowCalA, from);
        return;
    }

    if (strncmp(cmd, "CAL_B=", 6) == 0)
    {
        float val = (float)atof(&cmd[6]);
        if (val != val)                          /* NaN */
        {
            App_Printf("ERR,CAL_B_INVALID,src=%s\r\n", from);
            return;
        }
        g_FlowCalB = val;
        PID_Reset(&g_PumpPID);
        g_PumpSkipPIDCount = PUMP_SKIP_PID_SAMPLES;
        if (g_PumpTargetFlow_x100 == 0)
            Pump_Stop();
        else
            Pump_ApplyOpenLoop(g_PumpTargetFlow_x100);
        App_Printf("CAL,B=%.3f,src=%s\r\n", g_FlowCalB, from);
        return;
    }

    /* 未知指令 */
    App_Printf("UNKNOWN_CMD,src=%s,%s\r\n", from, cmd);
}


/**************************************************
 * 函数: main
 * 说明: 主循环 — 水泵+喷头联合控制, 支持 USB/WiFi 双通道
 *
 * 硬件:
 *   水泵 PWM → TIM3_CH1 (PA6)
 *   喷头 PWM → TIM3_CH2 (PA7)
 *   流量传感器 → PA0 (EXTI + TIM2 定时采样)
 *   按键 KEY1~4
 *   USB 串口 → USART1 (PA9/PA10), 115200
 *   WiFi ESP8266 → USART2 (PA2/PA3), 115200
 *
 * 控制逻辑:
 *   每秒读取流量 → 开环或 PID 调节水泵 PWM
 *   同时通过 PrintPumpState("AUTO") 上报 PC 端
 **************************************************/
int main(void)
{
    char     serial_cmd[APP_CMD_BUF_SIZE];
    char     wifi_cmd[APP_CMD_BUF_SIZE];
    uint8_t  key_num;
    float    actual_flow;
    uint32_t pulse_count;

    /* ---- 硬件初始化: 先让 PWM 输出安全停止脉宽, 最后再连 WiFi ---- */
    Delay_Init();
    Serial_Init();              /* USART1 — USB 串口 */
    PWM_Init();                 /* TIM3 — 水泵/喷头/风机 PWM */
    Fan_Init();                 /* TIM3_CH3 — 风机最低油门 + 解锁计时 */
    Nozzle_Init();              /* 喷头 CH2 停止 */
    Pump_Stop();                /* 水泵 CH1 停止 */
    FlowSensor_Init();          /* PA0 脉冲计数 + TIM2 每秒采样 */
    Key_Init();                 /* 板载按键 */

    /* ---- PID 初始化 ---- */
    PID_Init(&g_PumpPID,
             g_PID_Kp, g_PID_Ki, g_PID_Kd,
             PUMP_PID_TS_S,
             PUMP_PID_OUT_MIN, PUMP_PID_OUT_MAX,
             PUMP_PID_INT_MIN, PUMP_PID_INT_MAX);

    /* ---- 初始状态: 全部停止 ---- */
    g_PumpMode = PUMP_MODE_OPEN;
    g_PumpTargetFlow_x100 = 0;
    g_NozzleTargetRPM = 0;
    g_LastFlowTick = g_msTicks;

    /* ---- WiFi 最后初始化 ----
     * 连接热点可能阻塞，因此先为水泵和喷头分别设置停止脉宽。
     */
    WIFI_Init();

    /* ---- 启动信息 ---- */
    App_Printf("\r\n");
    App_Printf("====================================\r\n");
    App_Printf(" Pump + Nozzle + WiFi System Ready\r\n");
    App_Printf(" USB Serial  : USART1, 115200\r\n");
    App_Printf(" WiFi (ESP8266): USART2, STA mode\r\n");
    App_Printf("   ESP8266 IP: %s\r\n", WIFI_GetIP());
    App_Printf("   TCP Server: %s:8080\r\n", WIFI_GetIP());
    App_Printf(" Type HELP for command list\r\n");
    App_Printf("====================================\r\n");

    PrintPumpState("BOOT");
    PrintNozzleState("BOOT");
    PrintFanState("BOOT");

    /* ========================================
     * 主循环 (10ms 周期)
     * ======================================== */
    while (1)
    {
        /* ---- ① USB 串口指令 ---- */
        if (Serial_ReadLine(serial_cmd, sizeof(serial_cmd)))
        {
            ProcessCommand(serial_cmd, "SERIAL");
        }

        /* ---- ② WiFi 指令 ---- */
        if (WIFI_ReadLine(wifi_cmd, sizeof(wifi_cmd)))
        {
            ProcessCommand(wifi_cmd, "WIFI");
        }

        /* ---- ③ 板载按键 ---- */
        key_num = Key_GetNum();
        if (key_num != KEY_NONE)
        {
            ProcessKeyEvent(key_num);
        }

        /* ---- ④ 风机斜坡更新 (每 10ms 一次) ---- */
        Fan_Update();

        /* ---- ⑤ 流量传感器更新 (每秒一次) ---- */
        if (FlowSensor_ReadNewFlow(&actual_flow, &pulse_count))
        {
            uint32_t now = g_msTicks;
            float dt;

            g_LastActualFlow = actual_flow;
            g_LastPulseCount = pulse_count;

            /* 实际采样间隔: 主循环被串口/WiFi/按键拖慢时 PID 不能还按 1s 积分 */
            if (g_LastFlowTick == 0)
                dt = PUMP_PID_TS_S;
            else
                dt = (float)(now - g_LastFlowTick) / 1000.0f;
            g_LastFlowTick = now;

            if (dt < 0.2f) dt = 0.2f;
            if (dt > 5.0f) dt = 5.0f;

            /* 根据模式计算水泵输出 */
            if (g_PumpTargetFlow_x100 == 0)
            {
                PID_Reset(&g_PumpPID);
                Pump_Stop();
            }
            else if (g_PumpMode == PUMP_MODE_OPEN)
            {
                Pump_ApplyOpenLoop(g_PumpTargetFlow_x100);
            }
            else
            {
                /* PID 模式: 前几个周期先用开环稳定, 再切入 PID */
                if (g_PumpSkipPIDCount > 0)
                {
                    g_PumpSkipPIDCount--;
                    Pump_ApplyOpenLoop(g_PumpTargetFlow_x100);
                    g_PumpLastPIDOut = 0.0f;
                }
                else
                {
                    Pump_ApplyPID(g_PumpTargetFlow_x100, actual_flow, dt);
                }
            }

            /* 每秒自动上报流量数据, 供 PC 端实时曲线使用 (WiFi 为入队, 不阻塞) */
            PrintPumpState("AUTO");
        }

        /* ---- ⑥ 喷雾定时器 (SysTick 硬件精确计时, 持续模式不计时) ---- */
        if (g_SprayActive && !g_SprayContinuous)
        {
            if ((int32_t)(g_msTicks - g_SprayStartTick) >= (int32_t)g_SprayTimer_ms)
            {
                uint8_t stop_pump = g_SprayStopPump;

                /* 时间到: 喷头一定停 */
                g_SprayTimer_ms = 0;
                g_SprayActive = 0;
                g_SprayStopPump = 0;
                Nozzle_Stop();
                g_NozzleTargetRPM = 0;

                /* 只有 RUN 启动的喷雾才连泵一起停; 单纯 SPRAY 不碰水泵 */
                if (stop_pump)
                {
                    g_PumpTargetFlow_x100 = 0;
                    PID_Reset(&g_PumpPID);
                    g_PumpSkipPIDCount = PUMP_SKIP_PID_SAMPLES;
                    Pump_Stop();
                }

                App_Printf("SPRAY,STOP,TIME_UP,PWM=%d,SRC=%s\r\n",
                           g_SprayPWM_us, stop_pump ? "RUN" : "SPRAY");
            }
        }

        Delay_ms(10);                           /* 每轮末尾延时，循环周期还包含本轮处理时间 */
    }
}
