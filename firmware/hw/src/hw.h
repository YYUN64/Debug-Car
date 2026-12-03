/**
  ******************************************************************************
  * @file    hw.h
  * @brief   最底层硬件：延时/毫秒计数、两颗 LED、4 个按键
  *
  * 方案 C（2026-11-30）：跑在朋友的循迹车上，引脚按他那套改：
  *   LED1 = PA2（外接，高电平亮）    LED2 = PB5（外接，高电平亮）
  *   按键只有两个（他板子上就两个）：
  *     PA0 = NEXT（菜单里当成“下移”）
  *     PA1 = CONFIRM（短按 = 进入/执行，长按 700ms = 返回）
  *   OLED 软 I2C：PB8 = SCL、PB9 = SDA（见 oled.c）
  *   电机 / 灰度在 motor.c、track.c，循迹在 follow.c
  ******************************************************************************
  */

#ifndef HW_H
#define HW_H

#include <stdint.h>

void hw_init(void);

/** @brief 忙等延时（SysTick，1ms 精度），同时推进 millis() */
void delay_ms(uint32_t ms);

/** @brief 开机以来的毫秒数（由 delay_ms 推进） */
uint32_t millis(void);

/** @brief LED1（PA5，高电平点亮） */
void led1_set(int on);

/** @brief LED2（PA4，高电平点亮） */
void led2_set(int on);

/** @brief 扫描四个按键（PB1/PB0/PA7/PA6），返回 1~4；没有新按下返回 0（内部已消抖，每 5ms 调一次） */
int keys_scan(void);

/** PB1，按下返回 1 */
int key1_pressed(void);

#endif /* HW_H */
