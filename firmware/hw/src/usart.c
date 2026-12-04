/**
  ******************************************************************************
  * @file    usart.c
  * @brief   调试串口：USART1（PA9=TX / PA10=RX），115200 8N1，轮询发送
  *
  * 主频 8MHz：USARTDIV = 8MHz / (16 × 115200) = 4.34 → BRR = 0x45
 * （写成 8MHz/115200=69.4 是错的，那样实际只有 7200 波特）
  ******************************************************************************
  */

#include "usart.h"
#include "regs.h"

void uart_init(void) {
	RCC->APB2ENR |= RCC_APB2ENR_IOPAEN | RCC_APB2ENR_USART1EN;

	/* PA9 = 复用推挽 50MHz（0xB）；PA10 = 浮空输入（0x4） */
	GPIOA->CRH = (GPIOA->CRH & ~(0xFU << 4))  | (0xBU << 4);
	GPIOA->CRH = (GPIOA->CRH & ~(0xFU << 8))  | (0x4U << 8);

	USART1->BRR = 0x45U;
	USART1->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE;
}

void uart_putc(int c) {
	while ((USART1->SR & USART_SR_TXE) == 0U) {
	}
	USART1->DR = (uint32_t)(c & 0xFF);
}

void uart_puts(const char *s) {
	while (*s != '\0') {
		uart_putc(*s);
		s++;
	}
}

/* 非阻塞收一个字节：没有数据返回 -1 */
int uart_getc(void) {
	if ((USART1->SR & USART_SR_RXNE) == 0U) {
		return -1;
	}
	return (int)(USART1->DR & 0xFFU);
}

void uart_put_int(int v) {
	char buf[12];
	int i = 0;
	int neg = 0;

	if (v < 0) {
		neg = 1;
		v = -v;
	}

	if (v == 0) {
		uart_putc('0');
		return;
	}

	while (v > 0 && i < 11) {
		buf[i] = (char)('0' + (v % 10));
		v = v / 10;
		i++;
	}

	if (neg) {
		uart_putc('-');
	}

	while (i > 0) {
		i--;
		uart_putc(buf[i]);
	}
}
