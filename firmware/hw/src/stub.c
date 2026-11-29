/**
  ******************************************************************************
  * @file    stub.c
  * @brief   板端没有 libc：给 ../menu/action.c 里的 printf / time 补实现
  *
  * action.c 里有 16 处 printf（屏幕上没地方显示）和 2 处 time(NULL)（算运行时间）。
  * 与其改 action.c（PC 版还要用它），不如在这里给两个同名函数：
  *   printf(...)   什么也不做，返回 0
  *   time(NULL)    返回“开机以来的秒数”，于是“运行时间”照样是准的
  *
  * 这样 PC 版（menu_pc.c + 标准库）不受影响，板端也能链接。
  ******************************************************************************
  */

#include <stdio.h>
#include <time.h>
#include "hw.h"

int printf(const char *fmt, ...) {
	(void)fmt;
	return 0;
}

time_t time(time_t *t) {
	time_t now = (time_t)(millis() / 1000U);

	if (t != 0) {
		*t = now;
	}

	return now;
}
