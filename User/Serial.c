/**
 * Serial.c — USB 串口驱动 (USART1)
 * ==================================
 * PA9  = USART1_TX → USB-TTL RXD
 * PA10 = USART1_RX → USB-TTL TXD
 *
 * 接收逻辑:
 *   中断中逐字节接收, 遇到 \r 或 \n 时认为一行结束
 *   Serial_ReadLine() 在主循环中轮询读取
 *
 * 可靠性处理:
 *   - 接收索引/标志/缓冲区均为 volatile (中断与主循环共享)
 *   - 上一行未被读走时, 新行直接丢弃, 不覆盖未读数据
 *   - 超长行进入丢弃状态, 直到换行符, 避免半行被当成指令
 *   - Serial_ReadLine() 在关中断状态下检查并取走整行
 */

#include "Serial.h"
#include "stm32f10x.h"
#include <stdio.h>
#include <stdarg.h>
#include <string.h>

/* ---- 接收缓冲区 (中断写入, 主循环读取) ---- */
static volatile char    Serial_RxBuffer[SERIAL_RX_BUF_LEN];
static volatile uint8_t Serial_RxIndex = 0;
static volatile uint8_t Serial_RxFlag  = 0;     /* 1=有新行就绪 */
static volatile uint8_t Serial_RxDiscard = 0;   /* 1=当前行超长, 丢弃到换行 */

/* ---- 发送格式化缓冲区 (仅主循环使用, 不放栈上) ---- */
static char Serial_PrintBuffer[SERIAL_PRINT_BUF_SIZE];


/**
 * Serial_Init — USART1 初始化 (115200, 8N1)
 */
void Serial_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    USART_InitTypeDef USART_InitStructure;
    NVIC_InitTypeDef NVIC_InitStructure;

    /* 使能 USART1 和 GPIOA 时钟 */
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1 | RCC_APB2Periph_GPIOA, ENABLE);

    /* PA9: 复用推挽输出 (TX) */
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_9;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    /* PA10: 浮空输入 (RX) */
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_10;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    /* USART1: 115200, 8数据位, 1停止位, 无校验 */
    USART_InitStructure.USART_BaudRate = 115200;
    USART_InitStructure.USART_WordLength = USART_WordLength_8b;
    USART_InitStructure.USART_StopBits = USART_StopBits_1;
    USART_InitStructure.USART_Parity = USART_Parity_No;
    USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_InitStructure.USART_Mode = USART_Mode_Tx | USART_Mode_Rx;
    USART_Init(USART1, &USART_InitStructure);

    /* 使能接收中断 */
    USART_ITConfig(USART1, USART_IT_RXNE, ENABLE);

    /* NVIC: 优先级组 2, 抢占=1, 子=1 */
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
    NVIC_InitStructure.NVIC_IRQChannel = USART1_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 1;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 1;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&NVIC_InitStructure);

    USART_Cmd(USART1, ENABLE);
}


/**
 * Serial_SendByte — 发送 1 字节
 */
void Serial_SendByte(uint8_t Byte)
{
    USART_SendData(USART1, Byte);
    while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET);  /* 等待发送完成 */
}


/**
 * Serial_SendString — 发送字符串 (以 '\0' 结束)
 */
void Serial_SendString(const char *String)
{
    if (String == 0) return;

    while (*String != '\0')
    {
        Serial_SendByte((uint8_t)(*String));
        String++;
    }
}


/**
 * Serial_Printf — 格式化打印 (最长 SERIAL_PRINT_BUF_SIZE-1 字节)
 * 说明: 使用静态缓冲区 + 有界 vsnprintf, 不再使用无界 vsprintf
 */
void Serial_Printf(const char *format, ...)
{
    va_list arg;

    if (format == 0) return;

    va_start(arg, format);
    vsnprintf(Serial_PrintBuffer, sizeof(Serial_PrintBuffer), format, arg);
    va_end(arg);

    Serial_SendString(Serial_PrintBuffer);
}


/**
 * Serial_ReadLine — 读取一行指令
 * 返回: 1=有新行, 0=没有
 */
uint8_t Serial_ReadLine(char *line, uint16_t max_len)
{
    uint16_t i;

    if (line == 0 || max_len == 0) return 0;

    /* 检查标志和取走数据必须在同一个临界区内完成 */
    __disable_irq();

    if (Serial_RxFlag == 0)
    {
        __enable_irq();
        return 0;
    }

    for (i = 0; i < (uint16_t)(max_len - 1); i++)
    {
        line[i] = Serial_RxBuffer[i];
        if (line[i] == '\0') break;
    }
    line[max_len - 1] = '\0';

    Serial_RxFlag = 0;
    __enable_irq();

    return 1;
}


/**
 * Serial_USART1_IRQHandler — USART1 接收中断
 * 逐字节接收, 遇 \r 或 \n 时置标志位
 */
void Serial_USART1_IRQHandler(void)
{
    uint8_t rx_data;

    if (USART_GetITStatus(USART1, USART_IT_RXNE) == SET)
    {
        rx_data = (uint8_t)USART_ReceiveData(USART1);

        if ((rx_data == '\r') || (rx_data == '\n'))
        {
            /* 收到换行: 当前缓冲内容即为一条完整指令 */
            if ((Serial_RxDiscard == 0) && (Serial_RxIndex > 0) && (Serial_RxFlag == 0))
            {
                Serial_RxBuffer[Serial_RxIndex] = '\0';
                Serial_RxFlag = 1;
            }

            Serial_RxIndex = 0;
            Serial_RxDiscard = 0;
        }
        else
        {
            if (Serial_RxFlag != 0)
            {
                /* 上一行还没被主循环取走: 丢弃本行, 不覆盖未读数据 */
                Serial_RxDiscard = 1;
            }
            else if (Serial_RxDiscard != 0)
            {
                /* 已进入丢弃状态, 等换行符复位 */
            }
            else if (Serial_RxIndex < (SERIAL_RX_BUF_LEN - 1))
            {
                Serial_RxBuffer[Serial_RxIndex] = (char)rx_data;
                Serial_RxIndex++;
            }
            else
            {
                /* 缓冲区溢出: 丢弃超长行 */
                Serial_RxDiscard = 1;
                Serial_RxIndex = 0;
            }
        }

        USART_ClearITPendingBit(USART1, USART_IT_RXNE);
    }
}
