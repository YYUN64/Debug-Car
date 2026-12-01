/**
  ******************************************************************************
  * @file    main_safe.c
  * @brief   安全模式：所有引脚设为输入（不输出、不驱动），只闪板载 LED。
  *
  * 用途：排查「芯片发热」。这版不驱动任何引脚、不开 PWM、不发串口，
  * 如果烧这版还热，就是硬件（短路/外设倒灌/芯片损坏）；不热就是程序里某个
  * 引脚在输出造成的。
  *
  * 编译：make -C firmware/hw SAFE=1
  ******************************************************************************
  */

#include <stdint.h>
#include "regs.h"

/* SysTick 1ms 计数（安全模式自己用，不依赖 hw.c） */
static volatile uint32_t s_ms = 0;

void SysTick_Handler(void) {
	s_ms++;
}

static void wait_ms(uint32_t ms) {
	uint32_t start = s_ms;
	while (s_ms - start < ms) {
	}
}

int main(void) {
	uint32_t i;

	/* 1) 先把所有 GPIO 设成“模拟输入”= 高阻，不输出任何电平 */
	GPIOA->CRL = 0x44444444U;
	GPIOA->CRH = 0x44444444U;
	GPIOB->CRL = 0x44444444U;
	GPIOB->CRH = 0x44444444U;
	GPIOC->CRL = 0x44444444U;
	GPIOC->CRH = 0x44444444U;

	/* 2) 关掉 TIM1（PWM 输出）和它的引脚 */
	TIM1->BDTR = 0;          /* MOE=0，输出全部关闭 */
	TIM1->CR1  = 0;          /* 停止计数 */
	TIM1->CCER = 0;          /* 关闭捕获/比较输出 */

	/* 3) 关掉 USART1（不驱动 PA9） */
	USART1->CR1 = 0;

	/* 4) SysTick 1ms，只用来闪灯 */
	SYSTICK->LOAD = 7999;
	SYSTICK->VAL  = 0;
	SYSTICK->CTRL = 7;

	/* 5) 只把 PC13（板载 LED，低电平亮）设成输出，其余保持输入 */
	GPIOC->CRH = (GPIOC->CRH & ~(0xFU << 20)) | (0x2U << 20);

	for (;;) {
		/* 慢闪：亮 100ms，灭 900ms */
		GPIOC->BRR = (1U << 13);
		wait_ms(100);
		GPIOC->BSRR = (1U << 13);
		wait_ms(900);

		/* 保险：每轮再确认一次高阻（防止别的地方改回来） */
		for (i = 0; i < 1; i++) {
			GPIOA->CRL = 0x44444444U;
			GPIOA->CRH = 0x44444444U;
			GPIOB->CRL = 0x44444444U;
			GPIOB->CRH = 0x44444444U;
			SYSTICK->CTRL = 7;
		}
	}
}
