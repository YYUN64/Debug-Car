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

/* 巡线屏（第 3 屏）底部：5 个格子，实心 = 这一路压黑线 */
static void draw_track_bar(void)
{
	int i;
	int y;
	int x0;
	int m = track_mask();

	for (i = 0; i < 5; i++) {
		x0 = 4 + i * 25;
		if ((m >> i) & 1) {
			for (y = 50; y <= 60; y++) {
				gfx_hline(x0, x0 + 20, y);
			}
		}
		else {
			gfx_hline(x0, x0 + 20, 50);
			gfx_hline(x0, x0 + 20, 60);
		}
	}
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

	if (screen == 3) {                    /* 巡线屏：底部加一条传感器指示 */
		draw_track_bar();
	}

	oled_flush();                         /* 整屏推给屏幕，约 150ms */
}
