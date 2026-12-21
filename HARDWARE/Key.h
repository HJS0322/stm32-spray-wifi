/**
 * Key.h — 板载按键模块
 * ======================
 * PE0~PE3 四个按键, 低电平有效 (内部上拉)
 */

#ifndef __KEY_H
#define __KEY_H

#include "stm32f10x.h"

#define KEY_NONE    0           /* 没有按键按下 */
#define KEY_1       1           /* PE0 */
#define KEY_2       2           /* PE1 */
#define KEY_3       3           /* PE2 */
#define KEY_4       4           /* PE3 */

void Key_Init(void);
uint8_t Key_GetNum(void);       /* 扫描按键, 返回 KEY_1~4 或 KEY_NONE */

#endif
