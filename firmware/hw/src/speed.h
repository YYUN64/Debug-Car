/**
  ******************************************************************************
  * @file    speed.h
  * @brief   轮速测量 + 单环 PID（调参实验用，台架：车轮悬空）
  *
  * 量纲统一成“每 50ms 的编码器计数”：
  *   setpoint = 目标 ticks/50ms
  *   input    = 实测 ticks/50ms
  *   pwm      = 输出（0..860，和 follow.c 的 PWM_MAX 一致）
  * 增益用“放大 1000 倍的整数”保存（kp=2.0 存成 2000），全整数运算，不用浮点。
  ******************************************************************************
  */

#ifndef SPEED_H
#define SPEED_H

/* 清零积分、上一次误差、输出 */
void speed_reset(void);

/* 设置增益（都是放大 1000 倍的整数，必须 >= 0） */
void speed_set_gains(int kp_m, int ki_m, int kd_m);

/* 读当前增益（放大 1000 倍） */
void speed_get_gains(int *kp_m, int *ki_m, int *kd_m);

/* 位置式 PID：sp / meas 都是 ticks/50ms，返回 0..860 的 PWM */
int speed_pid(int sp, int meas);

#endif /* SPEED_H */
