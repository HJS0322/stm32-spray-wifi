/**
 * Bluetooth.c — HC-05 蓝牙驱动 (USART2)
 * =======================================
 * 接线: PA2(TX)→HC-05 RXD, PA3(RX)→HC-05 TXD
 *
 * 接收逻辑: 中断接收, 遇 \r/\n 时认为一行结束
 * 注意: 蓝牙和 WiFi 共用 USART2, 不可同时使用
 */

#include "Bluetooth.h"
#include <string.h>

#define BT_RX_BUF_SIZE 100              /* 接收缓冲区大小 */

static char g_BT_RxBuf[BT_RX_BUF_SIZE];         /* 中断写入的原始缓冲 */
static char g_BT_LineBuf[BT_RX_BUF_SIZE];       /* 提取出的完整行 */

static volatile uint16_t g_BT_RxIndex = 0;      /* 当前写位置 */
static volatile uint8_t  g_BT_LineReady = 0;    /* 1=有新行就绪 */


/**
 * Bluetooth_Init — 初始化 HC-05
 * @param bound: 蓝牙波特率 (HC-05 默认 9600)
 */
void Bluetooth_Init(uint32_t bound)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    USART_InitTypeDef USART_InitStructure;
    NVIC_InitTypeDef NVIC_InitStructure;

    /* 使能 GPIOA 和 USART2 时钟 */
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART2, ENABLE);

    /* PA2: 复用推挽 (TX) */
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_2;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    /* PA3: 浮空输入 (RX) */
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_3;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    /* USART2 配置 */
    USART_InitStructure.USART_BaudRate = bound;
    USART_InitStructure.USART_WordLength = USART_WordLength_8b;
    USART_InitStructure.USART_StopBits = USART_StopBits_1;
    USART_InitStructure.USART_Parity = USART_Parity_No;
    USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_InitStructure.USART_Mode = USART_Mode_Tx | USART_Mode_Rx;
    USART_Init(USART2, &USART_InitStructure);

    /* 开启接收中断 */
    USART_ITConfig(USART2, USART_IT_RXNE, ENABLE);

    /* NVIC: 优先级 = 2.2 */
    NVIC_InitStructure.NVIC_IRQChannel = USART2_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 2;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 2;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&NVIC_InitStructure);

    USART_Cmd(USART2, ENABLE);
}


/**
 * Bluetooth_SendByte — 发送 1 字节
 */
void Bluetooth_SendByte(uint8_t byte)
{
    USART_SendData(USART2, byte);
    while (USART_GetFlagStatus(USART2, USART_FLAG_TXE) == RESET);
}


/**
 * Bluetooth_SendString — 发送字符串 (以 '\0' 结束)
 */
void Bluetooth_SendString(const char *str)
{
    while (*str != '\0')
    {
        Bluetooth_SendByte((uint8_t)(*str));
        str++;
    }
}


/**
 * Bluetooth_ReadLine — 读取一行蓝牙数据
 * 返回: 1=有新行, 0=没有
 */
uint8_t Bluetooth_ReadLine(char *buf, uint16_t len)
{
    uint16_t i;

    if (g_BT_LineReady == 0) return 0;
    if (len == 0) return 0;

    /* 复制时关中断, 防止 ISR 修改正在拷贝的数据 */
    USART_ITConfig(USART2, USART_IT_RXNE, DISABLE);

    for (i = 0; i < len - 1; i++)
    {
        buf[i] = g_BT_LineBuf[i];
        if (g_BT_LineBuf[i] == '\0') break;
    }
    buf[len - 1] = '\0';

    g_BT_LineReady = 0;
    memset(g_BT_LineBuf, 0, BT_RX_BUF_SIZE);

    USART_ITConfig(USART2, USART_IT_RXNE, ENABLE);

    return 1;
}


/**
 * USART2_IRQHandler — USART2 接收中断 (蓝牙模式)
 * 把字符写入接收缓冲区, 遇换行时置标志
 *
 * 注意: 如果蓝牙和 WiFi 共用 USART2, 这个函数会被 WIFI.c 中的同名函数覆盖.
 *       链接时只能保留其中一个模块.
 */
void USART2_IRQHandler(void)
{
    uint8_t res;
    uint16_t i;

    if (USART_GetITStatus(USART2, USART_IT_RXNE) != RESET)
    {
        res = (uint8_t)USART_ReceiveData(USART2);

        if (res == '\r' || res == '\n')
        {
            /* 收到换行: 把接收缓冲内容复制到行缓冲 */
            if (g_BT_RxIndex > 0)
            {
                if (g_BT_LineReady == 0)
                {
                    for (i = 0; i < g_BT_RxIndex; i++)
                        g_BT_LineBuf[i] = g_BT_RxBuf[i];

                    g_BT_LineBuf[g_BT_RxIndex] = '\0';
                    g_BT_LineReady = 1;
                }

                g_BT_RxIndex = 0;
                memset(g_BT_RxBuf, 0, BT_RX_BUF_SIZE);
            }
        }
        else
        {
            if (g_BT_RxIndex < BT_RX_BUF_SIZE - 1)
            {
                g_BT_RxBuf[g_BT_RxIndex] = (char)res;
                g_BT_RxIndex++;
            }
            else
            {
                /* 溢出, 丢弃当前行 */
                g_BT_RxIndex = 0;
                memset(g_BT_RxBuf, 0, BT_RX_BUF_SIZE);
            }
        }

        USART_ClearITPendingBit(USART2, USART_IT_RXNE);
    }
}
