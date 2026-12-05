/**
  ******************************************************************************
  * @file    track.c
  * @brief   八路灰度：I2C（模块 0x12，寄存器 0x30），软件 I2C 在 PB10/PB11
  *
  * 关键实测（2026-12-04，三速对比）：
  *   dly=6（约 150kHz）→ 模块跟不上，丢前两位（X1 跑到 bit5、X7/X8 消失）
  *   dly=20（约 38kHz）→ 8 位完整、逐路对应
  *   所以速度必须慢，别为了“快”把它调小。
  *
  * 协议：地址 0x12；读寄存器 0x30 得 1 字节
  *       bit7..bit0 = X1..X8；1 = 白底，0 = 黑线
  * 本文件统一成：bit0 = X1 最左 … bit7 = X8 最右，1 = 压黑线。
  ******************************************************************************
  */

#include "track.h"
#include "regs.h"

#define IR_ADDR       0x12U
#define IR_REG_DATA   0x30U
#define IR_REG_ADJUST 0x01U

#define G_SCL_PIN     10U      /* PB10 */
#define G_SDA_PIN     11U      /* PB11 */

#define I2C_DLY_LOOPS 20       /* ≈38kHz；改小会丢位！ */

static int s_ok = 0;
static unsigned s_latch = 0;   /* 读到的每一位都锁存，直到显式清除 */
static int s_raw = 0;

static void dly(void)
{
	volatile int i;
	for (i = 0; i < I2C_DLY_LOOPS; i++) {
	}
}

static void scl(int h)
{
	if (h) GPIOB->BSRR = (1U << G_SCL_PIN);
	else   GPIOB->BRR  = (1U << G_SCL_PIN);
}

static void sda(int h)
{
	if (h) GPIOB->BSRR = (1U << G_SDA_PIN);
	else   GPIOB->BRR  = (1U << G_SDA_PIN);
}

static void sda_in(void)
{
	GPIOB->BSRR = (1U << G_SDA_PIN);
	GPIOB->CRH  = (GPIOB->CRH & ~(0xFU << 12)) | (0x8U << 12);
}

static void sda_out(void)
{
	GPIOB->CRH  = (GPIOB->CRH & ~(0xFU << 12)) | (0x6U << 12);
	GPIOB->BSRR = (1U << G_SDA_PIN);
}

static void bus_init(void)
{
	GPIOB->BSRR = (1U << G_SCL_PIN) | (1U << G_SDA_PIN);
	GPIOB->CRH  = (GPIOB->CRH & ~0xFF00UL) | 0x6600UL;   /* PB10/PB11 开漏 */
}

static void i2c_start(void) { sda(1); dly(); scl(1); dly(); sda(0); dly(); scl(0); dly(); }
static void i2c_stop(void)  { sda(0); dly(); scl(1); dly(); sda(1); dly(); }

static int wr(uint8_t b)
{
	int i;
	int ack;

	for (i = 0; i < 8; i++) {
		if (b & 0x80U) sda(1); else sda(0);
		dly(); scl(1); dly(); scl(0); dly();
		b = (uint8_t)(b << 1);
	}

	sda_in(); dly();
	scl(1); dly();
	ack = ((GPIOB->IDR & (1U << G_SDA_PIN)) == 0U) ? 1 : 0;
	scl(0); dly();
	sda_out(); dly();

	return ack;
}

static uint8_t rd(int ack)
{
	uint8_t b = 0;
	int i;

	sda_in(); dly();
	for (i = 0; i < 8; i++) {
		scl(1); dly();
		b = (uint8_t)((b << 1) | (((GPIOB->IDR & (1U << G_SDA_PIN)) != 0U) ? 1 : 0));
		scl(0); dly();
	}

	sda_out();
	if (ack) GPIOB->BRR  = (1U << G_SDA_PIN);
	else     GPIOB->BSRR = (1U << G_SDA_PIN);
	dly(); scl(1); dly(); scl(0); dly();
	GPIOB->BSRR = (1U << G_SDA_PIN);

	return b;
}

void track_init(void)
{
	bus_init();
}

void track_calibrate(int mode)
{
	uint8_t v = mode ? 1U : 0U;

	i2c_start();
	if (!wr((uint8_t)(IR_ADDR << 1)))     { i2c_stop(); return; }
	if (!wr(IR_REG_ADJUST))               { i2c_stop(); return; }
	wr(v);
	i2c_stop();
}

int track_mask(void)
{
	uint8_t raw = 0;
	int m = 0;
	int i;

	i2c_start();
	if (!wr((uint8_t)(IR_ADDR << 1)) || !wr(IR_REG_DATA)) {
		i2c_stop();
		s_ok = 0;
		return 0;
	}

	i2c_start();                       /* 重复起始 */
	if (!wr((uint8_t)((IR_ADDR << 1) | 1U))) {
		i2c_stop();
		s_ok = 0;
		return 0;
	}

	raw = rd(0);
	i2c_stop();

	s_ok = 1;
	s_raw = raw;
	s_latch |= (unsigned)m;

	/* 官方：bit7..bit0 = X1..X8，0 = 黑线
	 * 统一成 bit0 = X1，1 = 压黑线 → 取反并倒序 */
	for (i = 0; i < 8; i++) {
		if (((raw >> (7 - i)) & 1U) == 0U) {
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
unsigned track_latch(void)
{
	return s_latch;
}

void track_latch_clear(void)
{
	s_latch = 0;
}

int track_raw(void)           { return s_raw; }
int track_ok(void)            { return s_ok; }
int track_frames(void)        { return 0; }
void track_keepalive(void)    { }
