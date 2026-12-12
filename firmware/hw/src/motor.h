/**
  ******************************************************************************
  * @file    motor.h
  * @brief   电机驱动（TB6612）：方向脚 PB12~PB15，PWM 走 TIM1_CH1/CH4
  ******************************************************************************
  */

#ifndef MOTOR_H
#define MOTOR_H

/* 初始化方向脚和 TIM1 PWM（1kHz） */
void motor_init(void);

/* left / right：-1000 ~ +1000，正数前进；小于死区就停 */
void motor_set(int left, int right);

/* 两轮都停（滑行） */
void motor_stop(void);

/* 1 = 停转时短接刹车（转弯内轮用），0 = 滑行 */
void motor_set_brake(int on);

#endif /* MOTOR_H */
