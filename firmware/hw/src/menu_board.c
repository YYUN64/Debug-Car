#include "menu.h"
#include "gfx.h"
#include "oled.h"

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

	oled_flush();                         /* 整屏推给屏幕，约 150ms */
}
