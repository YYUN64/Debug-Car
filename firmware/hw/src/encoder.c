/**
  ******************************************************************************
  * @file    encoder.c
  * @brief   霍尔编码器轮询解码（四倍频按两相状态表）
  *
  * 每个轮子读 A/B 两相组成 2 位状态，和上一次状态查表得到 +1 / -1 / 0。
  * 主循环里调得越勤越准；现在主循环一圈几微秒，够用。
  ******************************************************************************
  */

#include "encoder.h"
#include "regs.h"

/* 状态转移表：[上次状态(2位) << 2 | 本次状态(2位)] -> 增量 */
static const signed char qtab[16] = {
	 0, +1, -1,  0,
	-1,  0,  0, +1,
	+1,  0,  0, -1,
	 0, -1, +1,  0
};

static int l_prev = 0;
static int r_prev = 0;
static uint32_t l_count = 0;
static uint32_t r_count = 0;

void encoder_init(void) {
	/* PA6 / PA7：上拉输入（0x8） */
	GPIOA->CRL = (GPIOA->CRL & ~(0xFU << 24)) | (0x8U << 24);
	GPIOA->CRL = (GPIOA->CRL & ~(0xFU << 28)) | (0x8U << 28);
	GPIOA->ODR |= (1U << 6) | (1U << 7);

	/* PB6 / PB7：上拉输入（0x8） */
	GPIOB->CRL = (GPIOB->CRL & ~(0xFU << 24)) | (0x8U << 24);
	GPIOB->CRL = (GPIOB->CRL & ~(0xFU << 28)) | (0x8U << 28);
	GPIOB->ODR |= (1U << 6) | (1U << 7);

	l_prev = (int)(((GPIOA->IDR >> 6) & 3U));
	r_prev = (int)(((GPIOB->IDR >> 6) & 3U));
	l_count = 0;
	r_count = 0;
}

void encoder_update(void) {
	int ls = (int)(((GPIOA->IDR >> 6) & 3U));   /* PA7:PA6 */
	int rs = (int)(((GPIOB->IDR >> 6) & 3U));   /* PB7:PB6 */

	if (ls != l_prev) {
		l_count += qtab[(l_prev << 2) | ls];
		l_prev = ls;
	}

	if (rs != r_prev) {
		r_count += qtab[(r_prev << 2) | rs];
		r_prev = rs;
	}
}

int encoder_left(void) {
	return (int32_t)l_count;
}

int encoder_right(void) {
	return (int32_t)r_count;
}

void encoder_reset(void) {
	l_count = 0;
	r_count = 0;
}
