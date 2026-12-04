/**
  ******************************************************************************
  * @file    track.c
  * @brief   八路灰度：**串口模式**（模块 TX → PA10，115200）
  *
  * 串口协议（官方）：
  *   发 "$0,0,1#"  → 模块持续输出数字帧
  *   发 "$0,1,0#"  → 模拟帧；"$0,1,1#" → 两种都发
  *   发 "$1,0,0#"  → 进入校准
  *   数字帧格式： $D,x1:1,x2:0,x3:0,x4:0,x5:0,x6:0,x7:1,x8:1,#
  *                每位 1 = 白底，0 = 黑线（官方定义）
  *
  * 本文件统一成：bit0 = X1 最左 … bit7 = X8 最右，1 = 压黑线。
  *
  * 切换回 I2C 版本：把 TRACK_USE_UART 改成 0（track_i2c.c 里的代码保留在 git 历史里）。
  ******************************************************************************
  */

#include "track.h"
#include "usart.h"

#define TRACK_USE_UART        1    /* 1 = 串口，0 = I2C（当前 I2C 只测出 6 路） */

/* 模块报的是“1=白”，我们要“1=黑”，所以取反 */
#define TRACK_INVERT         1

static int s_ok = 0;
static int s_mask = 0;
static int s_raw = 0;           /* 最近一帧的原始 8 位（bit0 = x1 的原始值，方便调试） */
static int s_rx = 0;            /* 累计收到的字节数（调试：判断 PA10 到底有没有数据） */
static int s_last = -1;         /* 最近收到的字节 */

#if TRACK_USE_UART

static char s_buf[80];
static int  s_len = 0;

/* 从缓冲区里解析 "$D,x1:0,...#"；成功返回 1 */
static int parse_frame(char *f)
{
	int i;
	int mask = 0;

	/* 必须是以 'D' 开头的数字帧 */
	if (f[0] != 'D') {
		return 0;
	}

	for (i = 0; i < 8; i++) {
		char *p = f;
		int v = 0;

		/* 找 "xN:"：N = i+1 */
		while (*p != '\0') {
			if (p[0] == 'x' && p[1] == (char)('1' + i) && p[2] == ':') {
				v = (p[3] == '1') ? 1 : 0;
				break;
			}
			p++;
		}

		if (*p == '\0') {
			return 0;          /* 这一路没找到，整帧作废 */
		}

#if TRACK_INVERT
		if (v == 0) {
			mask |= (1 << i);  /* 模块说 0 = 黑 */
		}
#else
		if (v != 0) {
			mask |= (1 << i);
		}
#endif
	}

	s_mask = mask;
	s_ok = 1;

	return 1;
}

static void poll_uart(void)
{
	int c;

	while ((c = uart_getc()) >= 0) {
		s_rx++;
		s_last = c;

		if (c == '$') {
			s_len = 0;                 /* 新帧开始 */
		}
		else if (c == '#') {
			s_buf[s_len] = '\0';
			parse_frame(s_buf);
			s_len = 0;
		}
		else if (s_len < (int)sizeof(s_buf) - 1) {
			s_buf[s_len++] = (char)c;
		}
	}
}

void track_init(void)
{
	s_len = 0;
	s_ok = 0;
	s_mask = 0;

	uart_puts("$0,0,1#");    /* 让模块开始输出数字帧 */
}

void track_calibrate(int mode)
{
	if (mode) {
		uart_puts("$1,0,0#");     /* 进入校准：按模块说明在黑白底上各短按 KEY */
	}
}

int track_mask(void)
{
	poll_uart();
	return s_mask;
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

int track_read_reg(int reg)
{
	(void)reg;
	return -1;                       /* 串口模式没有寄存器 */
}

int track_raw(void)
{
	return s_raw;
}

int track_ok(void)
{
	return s_ok;
}

int track_rx_count(void)
{
	return s_rx;
}

int track_last_byte(void)
{
	return s_last;
}

#endif /* TRACK_USE_UART */
