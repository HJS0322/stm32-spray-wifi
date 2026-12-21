/**
 * Key.c — 按键驱动 (非阻塞扫描)
 * ==================
 * PE0~PE3: 内部上拉, 按下时读到低电平
 *
 * 旧实现按下后 while 等待释放, 会卡住主循环;
 * 现改为每 10ms 调用一次的消抖状态机:
 *   - 原始电平变化时重置消抖计时
 *   - 电平稳定 KEY_DEBOUNCE_MS 后才确认状态
 *   - 只在"按下"那一刻入队一次, 松开后复位
 */

#include "Key.h"
#include "Delay.h"

#define KEY_DEBOUNCE_MS     20
#define KEY_QUEUE_SIZE      8

typedef struct
{
    uint8_t  raw;           /* 最近一次原始电平: 1=按下 */
    uint8_t  stable;        /* 消抖后的稳定电平: 1=按下 */
    uint8_t  reported;      /* 本次按下是否已经上报过 */
    uint32_t change_ms;     /* 原始电平最后一次变化的时间 */
} KeyState_t;

static KeyState_t g_KeyState[4];
static uint8_t    g_KeyQueue[KEY_QUEUE_SIZE];
static uint8_t    g_KeyHead = 0;
static uint8_t    g_KeyTail = 0;

static const uint16_t g_KeyPins[4] =
{
    GPIO_Pin_0, GPIO_Pin_1, GPIO_Pin_2, GPIO_Pin_3
};


/**
 * Key_Init — 初始化 PE0~PE3 为上拉输入
 */
void Key_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    uint8_t i;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOE, ENABLE);

    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_0 | GPIO_Pin_1 | GPIO_Pin_2 | GPIO_Pin_3;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;           /* 内部上拉输入 */
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOE, &GPIO_InitStructure);

    for (i = 0; i < 4; i++)
    {
        g_KeyState[i].raw = 0;
        g_KeyState[i].stable = 0;
        g_KeyState[i].reported = 0;
        g_KeyState[i].change_ms = g_msTicks;
    }

    g_KeyHead = 0;
    g_KeyTail = 0;
}


/**
 * Key_QueuePush — 按键事件入队 (队列满则丢弃最新事件)
 */
static void Key_QueuePush(uint8_t key)
{
    uint8_t next = (uint8_t)((g_KeyHead + 1) % KEY_QUEUE_SIZE);

    if (next != g_KeyTail)
    {
        g_KeyQueue[g_KeyHead] = key;
        g_KeyHead = next;
    }
}


/**
 * Key_GetNum — 扫描四个按键, 返回一个待处理事件
 * 返回: KEY_1~KEY_4 或 KEY_NONE
 * 说明: 函数不阻塞, 主循环每 10ms 调用一次即可.
 */
uint8_t Key_GetNum(void)
{
    uint8_t i;
    uint32_t now = g_msTicks;

    for (i = 0; i < 4; i++)
    {
        uint8_t pressed = (GPIO_ReadInputDataBit(GPIOE, g_KeyPins[i]) == 0) ? 1 : 0;

        /* 原始电平变化: 重新开始消抖 */
        if (pressed != g_KeyState[i].raw)
        {
            g_KeyState[i].raw = pressed;
            g_KeyState[i].change_ms = now;
        }

        /* 电平稳定超过消抖时间, 才更新稳定状态 */
        if (((uint32_t)(now - g_KeyState[i].change_ms) >= KEY_DEBOUNCE_MS) &&
            (g_KeyState[i].stable != g_KeyState[i].raw))
        {
            g_KeyState[i].stable = g_KeyState[i].raw;

            if (g_KeyState[i].stable != 0)
            {
                if (g_KeyState[i].reported == 0)
                {
                    g_KeyState[i].reported = 1;
                    Key_QueuePush((uint8_t)(KEY_1 + i));
                }
            }
            else
            {
                g_KeyState[i].reported = 0;         /* 松开, 允许下次再上报 */
            }
        }
    }

    if (g_KeyTail != g_KeyHead)
    {
        uint8_t key = g_KeyQueue[g_KeyTail];
        g_KeyTail = (uint8_t)((g_KeyTail + 1) % KEY_QUEUE_SIZE);
        return key;
    }

    return KEY_NONE;
}
