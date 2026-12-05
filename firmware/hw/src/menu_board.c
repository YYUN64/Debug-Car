/**
  ******************************************************************************
  * @file    menu_board.c
  * @brief   板端渲染：把菜单画到 OLED；巡线屏额外画一条五路传感器指示
  ******************************************************************************
  */

#include "menu.h"
#include "gfx.h"
#include "oled.h"
#include "track.h"
#include "follow.h"
#include "hw.h"   /* millis */

/* 巡线屏（第 3 屏）底部：5 个格子，实心 = 这一路压黑线 */
static void draw_track_bar(void)
{
	int i;
	int y;
	int x0;
	int m = track_mask();

	/* 八路：每格 14 像素宽，间距 2，总宽 8×16-2 = 126，居中从 x=57 不起眼，
	 * 这里直接从 x=8 排到 x=134，够清楚 */
	for (i = 0; i < 8; i++) {
		x0 = 8 + i * 15;
		if ((m >> i) & 1) {
			for (y = 50; y <= 60; y++) {
				gfx_hline(x0, x0 + 12, y);
			}
		}
		else {
			/* 整块擦掉：只画上下边框会留下上次的实心，看着还是亮的 */
			for (y = 50; y <= 60; y++) {
				gfx_hline_off(x0, x0 + 12, y);
			}
			gfx_hline(x0, x0 + 12, 50);
			gfx_hline(x0, x0 + 12, 60);
		}
	}

	/* 调试：显示当前左右 PWM，判断转弯时到底谁快谁慢 */
	{
		char buf[16];
		int n = 0;
		int v = follow_left_pwm();
		int w = follow_right_pwm();

		{
			int mk = follow_mask();
			static const char hex[] = "0123456789ABCDEF";

			buf[n++] = 'M';
			buf[n++] = hex[(mk >> 4) & 0xF];
			buf[n++] = hex[mk & 0xF];
			buf[n++] = ' ';
		}

		buf[n++] = 'L';
		if (v >= 100) buf[n++] = (char)('0' + (v / 100) % 10);
		if (v >= 10)  buf[n++] = (char)('0' + (v / 10) % 10);
		buf[n++] = (char)('0' + v % 10);
		buf[n++] = ' ';
		buf[n++] = 'R';
		if (w >= 100) buf[n++] = (char)('0' + (w / 100) % 10);
		if (w >= 10)  buf[n++] = (char)('0' + (w / 10) % 10);
		buf[n++] = (char)('0' + w % 10);
		buf[n] = '\0';
		gfx_text(0, 40, buf);
	}
}

/* 跑完一圈后显示用时：T 12s（第 4 行） */
static void draw_lap_time(void)
{
	char buf[16];
	char tmp[8];
	int t = follow_lap_ms() / 1000;
	int n = 0;
	int i = 0;

	buf[i++] = 'T';
	buf[i++] = ' ';

	if (t == 0) {
		buf[i++] = '0';
	}
	else {
		while (t > 0 && n < 8) {
			tmp[n++] = (char)('0' + (t % 10));
			t = t / 10;
		}
		while (n > 0) {
			buf[i++] = tmp[--n];
		}
	}

	buf[i++] = 's';
	buf[i] = '\0';

	gfx_text(0, 50, buf);
}

void menu_render(void)
{
	int i;

	gfx_clear();                          /* 清显存 */

	gfx_text_center(0, title[screen]);    /* 标题居中，y=0 贴顶；字高 12 → 占 0~11 */
	gfx_hline(0, GFX_WIDTH - 1, 12);      /* 分隔线放在 12，正好在标题下面，不压字 */

	for (i = 0; i < LINE; i++) {
		if (lines[i][0] != '\0') {    /* 空行不画 */
			gfx_text(0, 14 + i * 12, lines[i]);   /* 第 4 行 50~61，不越界 */
		}
	}

	if (screen == 3) {
		if (follow_finished() == 1) {
			draw_lap_time();              /* 回到起终点：显示圈时 */
		}
		else {
			draw_track_bar();             /* 跑的时候：显示 5 路传感器 */
		}
	}

	oled_flush();                         /* 整屏推给屏幕，约 150ms */
}
