/**
 * Serial.h — USB 串口模块 (USART1)
 * =================================
 * 注意: 实际实现位于 User/Serial.c; 本文件保留是为了兼容
 *       HARDWARE 目录下源文件的 #include "Serial.h".
 *
 * 接线: PA9=TX, PA10=RX
 * 波特率: 115200
 */

#ifndef __SERIAL_H
#define __SERIAL_H

#include "stm32f10x.h"
#include <stdio.h>

#define SERIAL_RX_BUF_LEN       64          /* 单行接收缓冲区大小 */
#define SERIAL_PRINT_BUF_SIZE   300         /* Serial_Printf 格式化缓冲区大小 */

void Serial_Init(void);
void Serial_SendByte(uint8_t Byte);
void Serial_SendString(const char *String);
void Serial_Printf(const char *format, ...);

/* 读取一行指令 (收到 \r 或 \n 时认为一行结束) */
uint8_t Serial_ReadLine(char *line, uint16_t max_len);

/* 中断服务函数 (由 stm32f10x_it.c 转发) */
void Serial_USART1_IRQHandler(void);

#endif
