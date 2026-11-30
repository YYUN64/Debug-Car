/**
  ******************************************************************************
  * @file    track.c
  * @brief   五路灰度读取与位置计算（朋友那台车的接线）
  *
  * 传感器是数字量模块：压黑线输出高（TRACK_ACTIVE_LEVEL = 高），
  * 所以引脚配成上拉输入，读到 1 就是“这一路压线”。
  ******************************************************************************
  */

#include "track.h"
#include "regs.h"

void track_init(void) {
	/* 五路都是上拉输入（0x8），ODR 置 1 选上拉 */
	GPIOA->CRL = (GPIOA->CRL & ~(0xFU << 16)) | (0x8U << 16);   /* PA4  */
	GPIOA->CRL = (GPIOA->CRL & ~(0xFU << 20)) | (0x8U << 20);   /* PA5  */
	GPIOA->CRH = (GPIOA->CRH & ~(0xFU << 16)) | (0x8U << 16);   /* PA12 */
	GPIOB->CRL = (GPIOB->CRL & ~0xFU)         | 0x8U;           /* PB0  */
	GPIOB->CRL = (GPIOB->CRL & ~(0xFU << 4))  | (0x8U << 4);    /* PB1  */

	GPIOA->ODR |= (1U << 4) | (1U << 5) | (1U << 12);
	GPIOB->ODR |= (1U << 0) | (1U << 1);
}

int track_mask(void) {
	int m = 0;

	if ((GPIOA->IDR & (1U << 4))  != 0U) m |= 1;   /* 最左 */
	if ((GPIOA->IDR & (1U << 5))  != 0U) m |= 2;   /* 中左 */
	if ((GPIOA->IDR & (1U << 12)) != 0U) m |= 4;   /* 中   */
	if ((GPIOB->IDR & (1U << 0))  != 0U) m |= 8;   /* 中右 */
	if ((GPIOB->IDR & (1U << 1))  != 0U) m |= 16;  /* 最右 */

	return m;
}

int track_count(void) {
	int m = track_mask();
	int i;
	int n = 0;

	for (i = 0; i < 5; i++) {
		if ((m >> i) & 1) n++;
	}

	return n;
}

int track_position(void) {
	int m = track_mask();
	int i;
	int n = 0;
	int sum = 0;

	for (i = 0; i < 5; i++) {
		if ((m >> i) & 1) {
			sum += i - 2;      /* 权重：-2 -1 0 +1 +2 */
			n++;
		}
	}

	if (n == 0) {
		return 99;             /* 丢线 */
	}

	return (sum * 20) / n;     /* -20 ~ +20 */
}
