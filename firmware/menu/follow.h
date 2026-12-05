/**
  ******************************************************************************
  * @file    follow.h
  * @brief   循迹：启动 / 停止 / 每 5ms 调一次的循迹控制
  *
  * 板端实现在 firmware/hw/src/follow.c；PC 版（menu_pc.c）给空实现，
  * 这样 menu.c / action.c 两边都能编。
  ******************************************************************************
  */

#ifndef FOLLOW_H
#define FOLLOW_H

void follow_start(void);      /* 启动循迹（两轮先停住，等第一帧传感器） */
void follow_stop(void);       /* 停车 */
int  follow_running(void);    /* 1 = 正在跑 */
void follow_tick(int ms);     /* 控制循环，主循环每 5ms 喂一次 */

int  follow_finished(void);   /* 1 = 已回到起终点（十字）停车 */
int  follow_lap_ms(void);     /* 上一圈用时（毫秒）；没跑完为 0 */
int  follow_left_pwm(void);   /* 当前左轮 PWM（调试） */
int  follow_right_pwm(void);  /* 当前右轮 PWM（调试） */
int  follow_mask(void);       /* 当前灰度掩码（调试） */

#endif /* FOLLOW_H */
