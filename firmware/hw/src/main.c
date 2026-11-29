/**
  ******************************************************************************
  * @file    main.c
  * @brief   板端主循环：扫键 → 喂时间 → 脏了才重画
  *
  * 这一层只做“接线”，逻辑全在 ../menu：
  *   menu_init()   回主菜单、清 cursor
  *   menu_key(k)   处理一个键（1 上 / 2 下 / 3 进入 / 4 返回）
  *   menu_tick(ms) 把真实流逝的毫秒喂给 action.c 的 tick()（LED 交替靠它）
  *   menu_dirty()  读一次就清 0，避免每圈都刷屏
  *   menu_draw()   build() 填 lines[][]，再 menu_render() 送屏
  ******************************************************************************
  */

#include "hw.h"
#include "menu.h"
#include "action.h"
#include "oled.h"

int main(void) {
	uint32_t now;
	uint32_t last_scan = 0;
	uint32_t last_tick = 0;
	int key;
	int led1_now = -1;   /* 上一次同步给硬件的状态，-1 = 还没同步过 */
	int led2_now = -1;

	hw_init();      /* 时钟 / 引脚 / SysTick 1ms */
	oled_init();    /* 软件 I2C + SSD1306，内含 delay_ms(100) 等上电 */
	menu_init();
	menu_draw();    /* 开机先画一屏 */

	for (;;) {
		now = millis();

		/* 每 5ms 扫一次键（keys_scan 内部按“连续 3 次一致”消抖） */
		if (now - last_scan >= 5) {
			last_scan = now;
			key = keys_scan();
			if (key != 0) {
				menu_key(key);
			}
		}

		/* 把真实间隔喂进去：写死 tick(1) 会让 LED 交替变慢/卡住 */
		menu_tick((int)(now - last_tick));
		last_tick = now;

		/* 把 action.c 记的灯状态落到引脚上（变了才写寄存器） */
		if (led_state(0) != led1_now) {
			led1_now = led_state(0);
			led1_set(led1_now);
		}
		if (led_state(1) != led2_now) {
			led2_now = led_state(1);
			led2_set(led2_now);
		}

		/* 只有状态变了才重画：整屏刷一次约 150ms，每圈刷会卡住按键 */
		if (menu_dirty()) {
			menu_draw();
		}
	}

	return 0;
}
