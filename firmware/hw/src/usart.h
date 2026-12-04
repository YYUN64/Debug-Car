/**
  ******************************************************************************
  * @file    usart.h
  * @brief   调试串口：USART1，PA9 = TX、PA10 = RX，115200 8N1
  *
  * 注意：朋友车上 PA9/PA10 是超声波的 TRIG/ECHO，
  * 插调试线之前先把超声波模块的线拔掉，否则会打架。
  ******************************************************************************
  */

#ifndef USART_H
#define USART_H

void uart_init(void);
void uart_putc(int c);
void uart_puts(const char *s);
void uart_put_int(int v);

/** @brief 非阻塞收一个字节，没有数据返回 -1 */
int  uart_getc(void);

#endif /* USART_H */
