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
#include "track.h"

/* 刷屏期间也要推进循迹和编码器，否则整屏 60ms 里车是“瞎”的 */
static void poll_motion(void) {
	encoder_update();
	follow_tick(0);
}


int main(void) {
	uint32_t now;
	uint32_t last_scan = 0;
	uint32_t last_tick = 0;
	uint32_t last_follow = 0;
	uint32_t last_run_draw = 0;
	uint32_t last_enc = 0;
	uint32_t last_hb = 0;
	uint32_t last_trk = 0;
	int key;
	int led1_now = -1;
	int led2_now = -1;

	hw_init();      /* 时钟 / 引脚 / SysTick 1ms */
	uart_init();    /* 调试串口 115200（PA9=TX） */
	uart_puts("boot\r\n");
	oled_init();    /* 软件 I2C + SSD1306 */
	motor_init();   /* TB6612 + TIM1 PWM */
	track_init();   /* 五路灰度 */
	encoder_init(); /* 左右轮编码器 */
	menu_init();
	oled_set_poll(poll_motion);
	menu_draw();    /* 开机先画一屏 */

	for (;;) {
		now = millis();

		/* 编码器 1ms 轮询一次（太快会把导线毛刺也数进去） */
		if (now - last_enc >= 1) {
			last_enc = now;
			encoder_update();
		}

		track_keepalive();

		/* 没跑车时每 500ms 打一行灰度原始值，方便拔掉 OLED 对比 */
		if (follow_running() == 0 && now - last_trk >= 500) {
			last_trk = now;
			uart_puts("trk ");
			uart_put_int(track_raw());
			uart_puts(" ok=");
			uart_put_int(track_ok());
			uart_puts("\r\n");
		}

		/* 没在跑车时每秒一个心跳，确认串口通 */
		if (follow_running() == 0 && now - last_hb >= 1000) {
			last_hb = now;
			uart_puts("hb\r\n");
		}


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

		/* 循迹控制：5ms 一次 */
		if (now - last_follow >= 5) {
			follow_tick((int)(now - last_follow));
			last_follow = now;
		}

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
