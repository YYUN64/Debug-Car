/**
  ******************************************************************************
  * @file    track.c
  * @brief   八路灰度（I2C 模块）——**尚未接入**，先给空实现
  *
  * 现状（2026-12-03）：车主换回自己的硬件，灰度是 8 路 I2C 模块，
  * 型号/地址待确认，接好后在这里实现：
  *   1) 与 OLED 共用软件 I2C（PB11=SCL、PB10=SDA）或独立总线；
  *   2) track_mask() 返回 bit0..bit7 = X1..X8（最左..最右）；
  *   3) track_position() 用加权平均给出 ±40 左右的偏差；
  *   4) track_count() 返回压线路数。
  *
  * 未接模块时：mask = 0（当作看不到线），避免误判。
  ******************************************************************************
  */

#include "track.h"
#include "regs.h"

void track_init(void)
{
	/* 暂无 GPIO 需要配置（I2C 引脚由 oled.c 的软件 I2C 负责） */
}

int track_mask(void)
{
	return 0;      /* TODO: 读 I2C 灰度模块的 8 路状态 */
}

int track_count(void)
{
	return 0;
}

int track_position(void)
{
	return 99;     /* 丢线 */
}
