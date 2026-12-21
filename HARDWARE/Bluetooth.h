/**
 * Bluetooth.h — HC-05 蓝牙模块
 * ==============================
 * 接线: PA2=USART2_TX → HC-05 RXD
 *       PA3=USART2_RX → HC-05 TXD
 * 默认波特率: 9600 (HC-05 出厂默认)
 * 注意: 蓝牙和 WiFi 共用 USART2, 同一时间只能用一个
 */

#ifndef __BLUETOOTH_H
#define __BLUETOOTH_H

#include "stm32f10x.h"

void Bluetooth_Init(uint32_t bound);            /* 初始化并设置波特率 */
void Bluetooth_SendByte(uint8_t byte);
void Bluetooth_SendString(const char *str);
uint8_t Bluetooth_ReadLine(char *buf, uint16_t len);

#endif
