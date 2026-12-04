/**
  ******************************************************************************
  * @file    track.c
  * @brief   八路灰度（YAHBOOM YB-MUX04-2.0，I2C 地址 0x12）
  *
  * 接线（见 STM32 引脚说明）：
  *   模块 SCL → PB10（开漏输出，5V 耐压）
  *   模块 SDA → PB11（开漏输出，5V 耐压）
  *   模块 VCC → 5V（模块只支持 5V），GND 共地
  *   **独立总线**，不和 OLED（PB8/PB9，3.3V）共用，避免 5V 上拉打坏屏。
  *
  * 协议（厂家例程 bsp_IR_i2c.c）：
  *   写寄存器 0x01 = 1 → 进入校准；= 0 → 退出
  *   读寄存器 0x30    → 1 字节，bit7 = X1（最左） … bit0 = X8（最右）
  *
  * 本文件统一成：bit0 = 最左 … bit7 = 最右，1 = 压在黑线上。
  ******************************************************************************
  */

#include "track.h"
#include "regs.h"

#define IR_ADDR       0x12U
#define IR_REG_DATA   0x30U
#define IR_REG_ADJUST 0x01U

#define X7_PIN        3U       /* PB3：模块 X7 的数字输出 */
#define X8_PIN        4U       /* PB4：模块 X8 的数字输出 */

#define G_SCL_PIN     10U      /* PB10 */
#define G_SDA_PIN     11U      /* PB11 */

static int s_ok = 0;
static uint8_t s_raw = 0;   /* 模块返回的原始字节，调试用 */

/* ---------------- 软件 I2C（PB10/PB11），~100kHz ---------------- */

/* 8MHz，每圈约 5~8 个周期：12 圈 ≈ 8µs，SCL 约 60kHz */
static void dly(void)
{
	volatile int i;
	for (i = 0; i < 12; i++) {
	}
}

/* 释放 SCL 后等模块真的把它放开（支持时钟拉伸），超时返回 0 */
static int scl_wait_high(void)
{
	int t = 2000;

	while ((GPIOB->IDR & (1U << G_SCL_PIN)) == 0U) {
		if (--t <= 0) {
			return 0;
		}
	}

	return 1;
}

static void scl(int high)
{
	if (high) GPIOB->BSRR = (1U << G_SCL_PIN);
	else      GPIOB->BRR  = (1U << G_SCL_PIN);
}

static void sda(int high)
{
	if (high) GPIOB->BSRR = (1U << G_SDA_PIN);
	else      GPIOB->BRR  = (1U << G_SDA_PIN);
}

/* SDA 切成上拉输入（读从机时用）；位段 = (pin%8)*4，PB11 → CRH bits 12~15 */
static void sda_input(void)
{
	GPIOB->BSRR = (1U << G_SDA_PIN);
	GPIOB->CRH  = (GPIOB->CRH & ~(0xFU << 12)) | (0x8U << 12);
}

static void sda_output(void)
{
	GPIOB->CRH  = (GPIOB->CRH & ~(0xFU << 12)) | (0x6U << 12);
	GPIOB->BSRR = (1U << G_SDA_PIN);
}

static void i2c_init_bus(void)
{
	/* PB10 / PB11：开漏输出（0x6），PB10 → CRH bits 8~11，PB11 → bits 12~15 */
	GPIOB->BSRR = (1U << G_SCL_PIN) | (1U << G_SDA_PIN);
	GPIOB->CRH  = (GPIOB->CRH & ~0xFF00UL) | 0x6600UL;
}

static void start(void)
{
	sda(1); dly();
	scl(1); dly();
	sda(0); dly();
	scl(0); dly();
}

static void stop(void)
{
	sda(0); dly();
	scl(1); dly();
	sda(1); dly();
}

static int write_byte(uint8_t b)
{
	int i;
	int ack;

	for (i = 0; i < 8; i++) {
		if (b & 0x80U) sda(1);
		else           sda(0);
		dly();
		scl(1); dly();
		scl(0); dly();
		b = (uint8_t)(b << 1);
	}

	/* 读 ACK */
	sda_input(); dly();
	scl(1); dly();
	ack = ((GPIOB->IDR & (1U << G_SDA_PIN)) == 0U) ? 1 : 0;
	scl(0); dly();
	sda_output(); dly();

	return ack;
}

static uint8_t read_byte(int ack)
{
	uint8_t b = 0;
	int i;

	sda_input(); dly();
	for (i = 0; i < 8; i++) {
		scl(1);
		(void)scl_wait_high();     /* 等模块放开 SCL，否则会读到上一位 */
		dly();
		b = (uint8_t)((b << 1) | (((GPIOB->IDR & (1U << G_SDA_PIN)) != 0U) ? 1 : 0));
		scl(0); dly();
	}

	sda_output();
	if (ack) GPIOB->BRR  = (1U << G_SDA_PIN);
	else     GPIOB->BSRR = (1U << G_SDA_PIN);
	dly();
	scl(1); dly();
	scl(0); dly();
	GPIOB->BSRR = (1U << G_SDA_PIN);

	return b;
}

/* ---------------- 模块操作 ---------------- */

void track_init(void)
{
	/* PB3 / PB4：模块的数字输出是推挽 5V，这里配成浮空输入（0x4）即可 */
	GPIOB->CRL = (GPIOB->CRL & ~(0xFU << 12)) | (0x4U << 12);   /* PB3 */
	GPIOB->CRL = (GPIOB->CRL & ~(0xFU << 16)) | (0x4U << 16);   /* PB4 */

	i2c_init_bus();
}

void track_calibrate(int mode)
{
	uint8_t v = mode ? 1U : 0U;

	start();
	if (!write_byte((uint8_t)(IR_ADDR << 1))) { stop(); return; }
	if (!write_byte(IR_REG_ADJUST))           { stop(); return; }
	write_byte(v);
	stop();
}

int track_mask(void)
{
	uint8_t raw = 0;
	int m = 0;
	int i;

	start();
	if (!write_byte((uint8_t)(IR_ADDR << 1)) ||
	    !write_byte(IR_REG_DATA)) {
		stop();
		s_ok = 0;
		raw = 0;                  /* 读失败也别丢下 X7/X8 两路 GPIO */
	}
	else {
		start();
		if (!write_byte((uint8_t)((IR_ADDR << 1) | 1U))) {
			stop();
			s_ok = 0;
			raw = 0;
		}
		else {
			raw = read_byte(0);
			stop();
			s_ok = 1;
			s_raw = raw;
		}
	}

	/* 实测（2026-12-04，共地后）：
	 *   白底      raw = 1100 0000
	 *   遮住 X1   raw = 1110 0000   → X1 = bit5
	 *   遮住 X8   raw 不变          → 这一路没有输出
	 *   极性：1 = 黑线，0 = 白底
	 * 所以按 6 路解码：X1..X6 = bit5..bit0，统一成 bit0..bit5，1 = 压黑线
	 */
	m = 0;
	for (i = 0; i < 6; i++) {
		if ((raw >> (5 - i)) & 1U) {
			m |= (1 << i);
		}
	}

	/* X7 / X8：模块 I2C 没映射，这里从板上的数字输出脚直接读 */
	if ((GPIOB->IDR & (1U << X7_PIN)) != 0U) m |= (1 << 6);
	if ((GPIOB->IDR & (1U << X8_PIN)) != 0U) m |= (1 << 7);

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

	return (sum * 20 / n) - 70;   /* 约 ±42 */
}

int track_read_reg(int reg)
{
	uint8_t v = 0;

	start();
	if (!write_byte((uint8_t)(IR_ADDR << 1))) { stop(); return -1; }
	if (!write_byte((uint8_t)reg))             { stop(); return -1; }
	start();
	if (!write_byte((uint8_t)((IR_ADDR << 1) | 1U))) { stop(); return -1; }
	v = read_byte(0);
	stop();

	return (int)v;
}

int track_raw(void)
{
	return (int)s_raw;
}

int track_ok(void)
{
	return s_ok;
}
