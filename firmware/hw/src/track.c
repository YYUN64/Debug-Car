/**
  ******************************************************************************
  * @file    track.c
  * @brief   八路灰度：**串口模式**（模块 TX → PA10，115200 8N1）
  *
  * 官方协议（厂家例程 app_usart.c）：
  *   主控发 "$0,0,1#"      → 模块持续输出数字帧
  *         "$0,1,0#"      → 模拟帧；"$0,1,1#" → 两种都发
  *         "$1,0,0#"      → 进入校准（黑白采样仍按板上 KEY1）
  *   数字帧： $D,x1:0,x2:0,x3:0,x4:0,x5:0,x6:0,x7:0,x8:0#
  *            固定 43 字节，x1..x8 的值分别在偏移 6,11,16,21,26,31,36,41
  *            1 = 白底，0 = 黑线
  *   模拟帧： $A,x1:1000,...#（值长度可变，这里只做识别不解析）
  *
  * 本文件统一成：bit0 = X1 最左 … bit7 = X8 最右，1 = 压黑线。
  ******************************************************************************
  */

#include "track.h"
#include "usart.h"
#include "hw.h"

#define TRACK_INVERT   1        /* 模块 0 = 黑线 → 取反成 1 = 黑 */

static int s_ok = 0;            /* 收到过有效数字帧 */
static int s_mask = 0;
static int s_raw = 0;           /* 原始 8 位（bit7 = x1 的原始值），调试用 */
static int s_frames = 0;        /* 收到的有效数字帧数 */
static int s_dir = -1;          /* PA10 的方向：配合调试 */

static char s_buf[96];
static int  s_len = 0;
static int  s_in = 0;           /* 1 = 已见到 '$'，正在收帧 */

/* 解析 "$D,x1:v,...#"：p 指向 '$'，n 是帧长度（含 '$'，不含 '#'） */
static int parse_frame(const char *p, int n)
{
	int i;
	int mask = 0;
	int raw = 0;

	if (n < 3 || p[0] != '$' || p[1] != 'D') {
		return 0;
	}

	for (i = 0; i < 8; i++) {
		int off = 6 + i * 5;      /* 官方固定偏移 */
		int v;

		if (off >= n) {
			return 0;
		}

		if (p[off - 3] != 'x' || p[off - 2] != (char)('1' + i) || p[off - 1] != ':') {
			return 0;
		}

		v = (p[off] == '1') ? 1 : 0;

		raw = (raw << 1) | v;

#if TRACK_INVERT
		if (v == 0) {             /* 模块 0 = 黑线 */
			mask |= (1 << i);
		}
#else
		if (v != 0) {
			mask |= (1 << i);
		}
#endif
	}

	s_mask = mask;
	s_raw = raw;
	s_ok = 1;
	s_frames++;

	return 1;
}

static void poll_uart(void)
{
	int c;

	while ((c = uart_getc()) >= 0) {
		if (c == '$') {
			s_in = 1;
			s_len = 0;
			s_buf[s_len++] = (char)c;
		}
		else if (s_in) {
			if (c == '#') {
				parse_frame(s_buf, s_len);
				s_in = 0;
			}
			else if (s_len < (int)sizeof(s_buf) - 1) {
				s_buf[s_len++] = (char)c;
			}
			else {
				s_in = 0;         /* 太长，丢掉 */
			}
		}
	}
}

void track_init(void)
{
	s_len = 0;
	s_in = 0;
	s_ok = 0;
	s_mask = 0;
	s_raw = 0;
	s_frames = 0;

	uart_puts("$0,0,1#");     /* 让模块开始输出数字帧 */
}

void track_calibrate(int mode)
{
	if (mode) {
		uart_puts("$1,0,0#");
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

int track_frames(void)
{
	return s_frames;
}

int track_rx_count(void)
{
	return s_frames;                 /* 复用：屏幕上显示收到多少帧 */
}

int track_last_byte(void)
{
	return s_dir;
}

/* 每隔一段时间重发一次命令，防止模块上电晚于我们 */
void track_keepalive(void)
{
	static uint32_t last = 0;
	uint32_t now = millis();

	if (now - last > 1000) {
		last = now;
		if (s_frames == 0) {
			uart_puts("$0,0,1#");
		}
	}
}
