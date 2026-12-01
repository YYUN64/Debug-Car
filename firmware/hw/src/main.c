/**
  ******************************************************************************
  * @file    main.c
  * @brief   板端主循环：扫键 → 喂时间 → 循迹控制 → 脏了才重画
  *
  * 这一层只做“接线”：
  *   hw_init / oled_init / motor_init / track_init   开机初始化
  *   menu_*                                          菜单（../menu）
  *   follow_tick                                     循迹（follow.c）
  ******************************************************************************
  */

#include "hw.h"
#include "menu.h"
#include "action.h"
#include "oled.h"
#include "motor.h"
#include "track.h"
#include "follow.h"
#include "usart.h"
#include "encoder.h"

/* OLED 发送过程中也调用，避免整屏刷新拉长控制拍。 */
static void poll_motion(void) {
	encoder_update();
	follow_tick(0);
}

int main(void) {
	uint32_t now;
	uint32_t last_scan = 0;
	uint32_t last_tick = 0;
	uint32_t last_run_draw = 0;
	uint32_t last_hb = 0;
	int key;
	int was_running = 0;
	int led1_now = -1;
	int led2_now = -1;

	hw_init();      /* 时钟 / 引脚 / SysTick 1ms */
	uart_init();    /* 调试串口 115200（PA9=TX） */
	uart_puts("boot\r\n");
	oled_init();    /* 软件 I2C + SSD1306 */
	motor_init();   /* TB6612 + TIM1 PWM */
	track_init();   /* 五路灰度 */
	encoder_init(); /* 左右轮编码器 */
	oled_set_poll(poll_motion);
	menu_init();
	menu_draw();    /* 开机先画一屏 */

	for (;;) {
		poll_motion();
		now = millis();

		/* 每 5ms 扫一次键（两键：NEXT / CONFIRM，长按 CONFIRM = 返回） */
		if (now - last_scan >= 5) {
			last_scan = now;
			key = keys_scan();
			if (key != 0) {
				menu_key(key);
			}
		}

		/* 把真实间隔喂给菜单（LED 交替靠它） */
		menu_tick((int)(now - last_tick));
		last_tick = now;

		/* 到终点时马上让现有菜单刷新圈时。 */
		if (was_running && !follow_running()) menu_mark_dirty();
		was_running = follow_running();

		/* 没在跑的时候每秒打一个心跳，方便确认串口通不通 */
		if (follow_running() == 0 && now - last_hb >= 1000) {
			last_hb = now;
			uart_puts("hb\r\n");
		}

		/* 跑起来时每 1s 刷一次屏幕（4a 要求 1s 内更新；整屏 150ms 会占掉控制时间，别太频繁）（传感器条要跟着变） */
		if (follow_running() == 1 && now - last_run_draw >= 1000) {
			last_run_draw = now;
			menu_mark_dirty();
		}

		/* 把 action.c 记的灯状态落到引脚（变了才写寄存器） */
		if (led_state(0) != led1_now) {
			led1_now = led_state(0);
			led1_set(led1_now);
		}
		if (led_state(1) != led2_now) {
			led2_now = led_state(1);
			led2_set(led2_now);
		}

		/* 只有状态变了才重画：整屏刷一次约 150ms */
		if (menu_dirty()) {
			menu_draw();
		}
	}

	return 0;
}
