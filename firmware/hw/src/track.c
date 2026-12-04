/**
  ******************************************************************************
  * @file    track.c
  * @brief   八路灰度：**IO 直读模式**（模块板上的 X1~X8 数字输出脚）
  *
  * 为什么用 IO：I2C 读出来一直错位、串口模块不吐帧，IO 模式不需要任何协议，
  * 只读电平，最不容易出问题。
  *
  * 接法（从左到右 X1..X8）：
  *   X1 → PB3      X5 → PA4
  *   X2 → PB4      X6 → PA5
  *   X3 → PB2      X7 → PB0
  *   X4 → PA15     X8 → PB1
  *
  * 电平：模块 5V 供电时输出 5V。PB3/PB4/PB2/PA15 是 5V 耐压（FT），
  *       PA4/PA5/PB0/PB1 不耐 5V —— 模块能 3.3V 供电就全部安全；
  *       若必须 5V，后四路各加 2k/3k 分压。
  *
  * 极性：TRACK_BLACK_IS_ONE = 1 表示读到高电平是黑线（按实测调整这个宏即可）。
  ******************************************************************************
  */

#include "track.h"
#include "regs.h"

#define TRACK_BLACK_IS_ONE   1      /* 1 = 高电平是黑线；反了就改 0 */

typedef struct {
	int port;      /* 0 = GPIOA，1 = GPIOB */
	int pin;
} trk_pin_t;

/* X1..X8 */
static const trk_pin_t k_pins[8] = {
	{ 1, 3 },    /* X1 → PB3  */
	{ 1, 4 },    /* X2 → PB4  */
	{ 1, 2 },    /* X3 → PB2  */
	{ 0, 15 },   /* X4 → PA15 */
	{ 0, 4 },    /* X5 → PA4  */
	{ 0, 5 },    /* X6 → PA5  */
	{ 1, 0 },    /* X7 → PB0  */
	{ 1, 1 },    /* X8 → PB1  */
};

static void pin_input(int port, int pin)
{
	if (port == 0) {
		if (pin < 8) {
			GPIOA->CRL = (GPIOA->CRL & ~(0xFU << (pin * 4))) | (0x4U << (pin * 4));
		}
		else {
			GPIOA->CRH = (GPIOA->CRH & ~(0xFU << ((pin - 8) * 4))) | (0x4U << ((pin - 8) * 4));
		}
	}
	else {
		if (pin < 8) {
			GPIOB->CRL = (GPIOB->CRL & ~(0xFU << (pin * 4))) | (0x4U << (pin * 4));
		}
		else {
			GPIOB->CRH = (GPIOB->CRH & ~(0xFU << ((pin - 8) * 4))) | (0x4U << ((pin - 8) * 4));
		}
	}
}

static int pin_get(int port, int pin)
{
	uint32_t idr = (port == 0) ? GPIOA->IDR : GPIOB->IDR;

	return (int)((idr >> pin) & 1U);
}

void track_init(void)
{
	int i;

	for (i = 0; i < 8; i++) {
		pin_input(k_pins[i].port, k_pins[i].pin);
	}
}

void track_calibrate(int mode)
{
	(void)mode;      /* IO 模式没有软件校准，用模块上的 KEY1 */
}

int track_mask(void)
{
	int i;
	int m = 0;

	for (i = 0; i < 8; i++) {
		int v = pin_get(k_pins[i].port, k_pins[i].pin);

		if (TRACK_BLACK_IS_ONE) {
			if (v) m |= (1 << i);
		}
		else {
			if (!v) m |= (1 << i);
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
			sum += i;
		}
	}

	if (n == 0) {
		return 99;
	}

	return (sum * 20 / n) - 70;      /* 约 ±42 */
}

/* 兼容旧接口 */
int track_read_reg(int reg)   { (void)reg; return -1; }
int track_raw(void)           { return track_mask(); }
int track_ok(void)            { return 1; }
int track_frames(void)        { return 0; }
void track_keepalive(void)    { }
