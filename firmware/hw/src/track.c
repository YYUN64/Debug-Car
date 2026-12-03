/**
  ******************************************************************************
  * @file    track.c
  * @brief   八路灰度（I2C 模块，地址 0x12）
  *
  * 模块协议（来自厂家例程 bsp_IR_i2c.c）：
  *   写 0x01 = 1  → 进入校准模式（此时把车在线上来回推一遍）
  *   写 0x01 = 0  → 退出校准
  *   读 0x30      → 1 个字节，bit7 = X1（最左） … bit0 = X8（最右）
  *
  * 本文件把它转成统一格式：
  *   track_mask()  bit0 = X1 最左 … bit7 = X8 最右（和原来五路的语义一致）
  *   track_position()  ≈ -42..+42，右偏为正；丢线返回 99
  *   track_count()     压线路数 0..8
  ******************************************************************************
  */

#include "track.h"
#include "i2c_bus.h"

#define IR_ADDR       0x12U   /* 7 位地址 */
#define IR_REG_DATA   0x30U
#define IR_REG_ADJUST 0x01U

static int s_ok = 0;          /* 最近一次读取是否成功 */

void track_init(void)
{
	i2c_bus_init();
}

/* 进入/退出校准：mode=1 进入，0 退出 */
void track_calibrate(int mode)
{
	uint8_t v = mode ? 1U : 0U;
	(void)i2c_write_reg(IR_ADDR, IR_REG_ADJUST, &v, 1);
}

int track_mask(void)
{
	uint8_t raw = 0;
	int m = 0;
	int i;

	if (i2c_read_reg(IR_ADDR, IR_REG_DATA, &raw, 1) != 0) {
		s_ok = 0;
		return 0;             /* 读不到就当没有线，免得乱跑 */
	}
	s_ok = 1;

	/* 模块 bit7 = X1(最左) → 我们 bit0 = 最左，需要位序翻转 */
	for (i = 0; i < 8; i++) {
		if ((raw >> (7 - i)) & 1U) {
			m |= (1 << i);
		}
	}

	return m;
}

int track_count(void)
{
	int m = track_mask();
	int i;
	int n = 0;

	for (i = 0; i < 8; i++) {
		if ((m >> i) & 1) n++;
	}

	return n;
}

int track_position(void)
{
	int m = track_mask();
	int i;
	int n = 0;
	int sum = 0;

	for (i = 0; i < 8; i++) {
		if ((m >> i) & 1) {
			n++;
			sum += i;          /* 0..7，中心 3.5 */
		}
	}

	if (n == 0) {
		return 99;             /* 丢线 */
	}

	/* (sum/n - 3.5) × 12 ≈ ±42，和五路的 ±40 同一量级 */
	return (sum * 20 / n) - 70;
}

int track_ok(void)
{
	return s_ok;
}
