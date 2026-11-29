#include "id.h"
#include "menu.h"

// 信息显示屏（第 2 屏）：名字 / 学号 / 变量 a
// 由 menu.c 的 build() 在 screen == 2 时调用（menu.h 里有声明）
void build_info(void) {
	copy_text(lines[0], NAME);
	copy_text(lines[1], MY_ID);
	copy_text(lines[2], "a = 0");   // 临时写死；做串口（3b）时换成 int_to_text(a_get())
	for(int i = 3; i < LINE; i++) {
		lines[i][0] = '\0';
	} // 把下面的行全部清空
}
