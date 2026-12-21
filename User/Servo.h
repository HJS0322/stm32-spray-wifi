/**
 * Servo.h — 舵机模块
 * ===================
 * 使用 TIM3_CH1 输出 50Hz PWM
 * 注意: 本项目中 PWM 模块和 Servo 模块不共用 TIM3_CH1
 */

#ifndef __SERVO_H
#define __SERVO_H

void Servo_Init(void);
void Servo_SetPulse(uint16_t Pulse);       /* 设置脉冲宽度 (us) */
void Servo_SetAngle(float Angle);          /* 设置角度 (0° ~ 180°) */

#endif
