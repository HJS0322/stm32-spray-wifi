/**
 * WIFI.h — ESP8266 WiFi 模块
 * ============================
 * 接线: PA2=USART2_TX → ESP8266 RXD
 *       PA3=USART2_RX → ESP8266 TXD
 *       PA4=GPIO → ESP8266 RST (低电平复位)
 *
 * 工作模式: STA 模式, 连接手机热点
 * TCP Server: 端口 8080, 最大 4 个客户端
 *
 * 收发均为非阻塞:
 *   WIFI_SendString() 只把数据放入发送队列;
 *   WIFI_ReadLine() 每次调用都会推进接收解析和发送状态机.
 */

#ifndef __WIFI_H
#define __WIFI_H

#include "stm32f10x.h"

void WIFI_Init(void);
void WIFI_Process(void);                    /* 推进接收解析 + 发送状态机 */
void WIFI_SendString(const char *str);      /* 非阻塞: 入发送队列 */
uint8_t WIFI_ReadLine(char *buf, uint16_t len);
const char* WIFI_GetIP(void);

#endif
