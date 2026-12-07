/**
  ******************************************************************************
  * @file    tune.c
  * @brief   台架调参：CSV 遥测 + 串口指令解析 + 轮速闭环
  *
  * 一次 tick（50ms）做的事：
  *   1) 读编码器增量 → 本轮实测 ticks
  *   2) 上膛了就跑 speed_pid()，否则输出 0
  *   3) 打印一行 CSV（p,i,d 打的是“当前实际生效”的值）
  *   4) 收串口、攒够一行就解析
  *
  * 为什么 50ms：工具默认 BUFFER_SIZE=100 → 每轮 5 秒数据，
  * 控制周期和上报周期先合成一个节拍，省得两套定时互相打架。
  ******************************************************************************
  */

#include "tune.h"
#include "speed.h"
#include "encoder.h"
#include "motor.h"
#include "usart.h"
#include "hw.h"

#define TICK_MS        50      /* 控制 + 上报周期 */
#define CMD_TIMEOUT_MS 60000   /* 多久没收到指令就停车 */
#define LINE_MAX       64
#define PWM_MAX        860

static struct {
	int setpoint;      /* 目标 ticks/50ms */
	int armed;         /* 收到 SET 才置 1 */
	int last_left;
	int last_right;
	uint32_t last_tick;
	uint32_t last_cmd;
	int sp_min, sp_max;   /* SETPOINT 的护栏（工具那边也是 0<v<=500） */

	char line[LINE_MAX];
	int line_len;
} tn;

/* ---------------- 小工具：字符串 / 定点数解析 ---------------- */

static int starts(const char *s, const char *pre) {
	while (*pre != '\0') {
		if (*s != *pre) return 0;
		s++;
		pre++;
	}
	return 1;
}

/* 把 "123.45" / "1e-05" 解析成“放大 1000 倍的整数”。
 * 返回 1 成功，0 失败。成功后 *pp 停在数字后面。 */
static int parse_milli(const char **pp, int *out) {
	const char *p = *pp;
	long ip = 0;
	long fp = 0;
	int scale = 1;
	int neg = 0;
	int digits = 0;
	int exp = 0;
	int eneg = 0;
	long v;

	while (*p == ' ') p++;
	if (*p == '-') { neg = 1; p++; }
	else if (*p == '+') { p++; }

	while (*p >= '0' && *p <= '9') {
		ip = ip * 10 + (*p - '0');
		if (ip > 1000000) ip = 1000000;
		digits++;
		p++;
	}
	if (*p == '.') {
		p++;
		while (*p >= '0' && *p <= '9') {
			if (scale < 1000) {
				fp = fp * 10 + (*p - '0');
				scale *= 10;
			}
			digits++;
			p++;
		}
	}
	if (digits == 0) return 0;

	while (scale < 1000) {       /* 补成 3 位小数 */
		fp = fp * 10;
		scale *= 10;
	}
	v = ip * 1000 + fp;

	/* 科学计数法：工具的 Python 可能发 1e-05 这种 */
	if (*p == 'e' || *p == 'E') {
		p++;
		if (*p == '-') { eneg = 1; p++; }
		else if (*p == '+') { p++; }
		while (*p >= '0' && *p <= '9') {
			exp = exp * 10 + (*p - '0');
			if (exp > 9) exp = 9;
			p++;
		}
		while (exp > 0) {
			if (eneg) v = v / 10;
			else v = v * 10;
			exp--;
		}
	}

	if (neg) v = -v;
	*out = (int)v;
	*pp = p;
	return 1;
}

/* 找 "P:1.5" 这种字段；tag 是字母，必须紧跟冒号。
 * 返回 1 找到并解析成功。 */
static int field_milli(const char *s, char tag, int *out) {
	while (*s != '\0') {
		if (*s == tag && s[1] == ':') {
			const char *p = s + 2;
			return parse_milli(&p, out);
		}
		s++;
	}
	return 0;
}

/* ---------------- 打印 ---------------- */

/* 把放大 1000 倍的整数打成 "2.000" 这种形式（非负） */
static void put_milli(int m) {
	int f;
	if (m < 0) {
		uart_putc('-');
		m = -m;
	}
	uart_put_int(m / 1000);
	uart_putc('.');
	f = m % 1000;
	uart_putc((char)('0' + f / 100));
	uart_putc((char)('0' + (f / 10) % 10));
	uart_putc((char)('0' + f % 10));
}

static void report_status(void) {
	int kp, ki, kd;
	speed_get_gains(&kp, &ki, &kd);
	uart_puts("# STATUS: P=");
	put_milli(kp);
	uart_puts(" I=");
	put_milli(ki);
	uart_puts(" D=");
	put_milli(kd);
	uart_puts(" SP=");
	uart_put_int(tn.setpoint);
	uart_puts(" armed=");
	uart_put_int(tn.armed);
	uart_puts("\r\n");
}

/* ---------------- 指令 ---------------- */

static void disarm(const char *why) {
	tn.armed = 0;
	motor_stop();
	uart_puts("# STOP: ");
	uart_puts(why);
	uart_puts("\r\n");
}

static void handle_line(char *s) {
	int v;
	int kp = 0;
	int ki = 0;
	int kd = 0;
	int got = 0;

	/* 去掉行尾 \r */
	{
		int n = 0;
		while (s[n] != '\0') n++;
		if (n > 0 && s[n - 1] == '\r') s[n - 1] = '\0';
	}

	if (s[0] == '\0') return;

	if (starts(s, "SETPOINT:")) {
		const char *p = s + 9;
		if (parse_milli(&p, &v)) {
			v = v / 1000;
			if (v < tn.sp_min) v = tn.sp_min;
			if (v > tn.sp_max) v = tn.sp_max;
			tn.setpoint = v;
			tn.last_cmd = millis();
			uart_puts("# SETPOINT ");
			uart_put_int(tn.setpoint);
			uart_puts("\r\n");
		}
		return;
	}

	if (starts(s, "SET ")) {
		if (field_milli(s, 'P', &kp)) got = 1;
		if (field_milli(s, 'I', &ki)) got = 1;
		if (field_milli(s, 'D', &kd)) got = 1;
		if (got) {
			if (!tn.armed) {
				tn.armed = 1;
				speed_reset();
				tn.last_left = encoder_left();
				tn.last_right = encoder_right();
				uart_puts("# ARMED\r\n");
			}
			speed_set_gains(kp, ki, kd);
			/* 每轮 SET 都把输出清零重来：这样每一轮都是从 0 起的阶跃，
			 * 指标（超调/稳态误差）才有可比性；否则车一直在稳态，
			 * 工具看到的是"没有响应"，参数无从归因。 */
			speed_reset();
			tn.last_cmd = millis();
			report_status();
		}
		return;
	}

	if (starts(s, "RESET")) {
		speed_set_gains(2000, 100, 50);
		speed_reset();
		uart_puts("# RESET\r\n");
		return;
	}

	if (starts(s, "STOP")) {
		disarm("cmd");
		return;
	}

	if (starts(s, "STATUS")) {
		report_status();
		return;
	}

	uart_puts("# ERR unknown cmd\r\n");
}

static void poll_serial(void) {
	int c;
	int n = 0;

	while (n < 32) {
		c = uart_getc();
		if (c < 0) return;
		n++;

		if (c == '\n') {
			tn.line[tn.line_len] = '\0';
			handle_line(tn.line);
			tn.line_len = 0;
		}
		else if (tn.line_len < LINE_MAX - 1) {
			tn.line[tn.line_len] = (char)c;
			tn.line_len++;
		}
		else {
			tn.line_len = 0;      /* 超长行直接丢 */
		}
	}
}

/* ---------------- 主节拍 ---------------- */

void tune_init(void) {
	int i;

	tn.setpoint = 120;      /* 默认目标：120 ticks/50ms，先用低的 */
	tn.armed = 0;
	tn.last_tick = millis();
	tn.last_cmd = millis();
	tn.sp_min = 0;
	tn.sp_max = 500;        /* 和工具一致 */
	tn.line_len = 0;
	for (i = 0; i < LINE_MAX; i++) tn.line[i] = '\0';

	tn.last_left = encoder_left();
	tn.last_right = encoder_right();
	speed_set_gains(2000, 100, 50);   /* 初值：P=2.0 I=0.1 D=0.05 */
	speed_reset();
}

void tune_tick(void) {
	uint32_t now;
	int ticks;
	int out;
	int err;
	int kp, ki, kd;

	poll_serial();

	/* 按键：任何键都停车（台架安全） */
	if (keys_scan() != 0 && tn.armed) {
		disarm("key");
	}

	now = millis();

	/* 超时保护：工具在等 LLM 的时候可能十几秒不发东西 */
	if (tn.armed && (now - tn.last_cmd) > CMD_TIMEOUT_MS) {
		disarm("timeout");
	}

	if ((now - tn.last_tick) < TICK_MS) return;
	tn.last_tick = now;

	/* 本周期编码器增量 */
	ticks = encoder_left() - tn.last_left;
	tn.last_left = encoder_left();
	tn.last_right = encoder_right();

	if (tn.armed) {
		out = speed_pid(tn.setpoint, ticks);
	}
	else {
		out = 0;
		speed_reset();
	}

	motor_set(out, out);
	led1_set(tn.armed ? 1 : 0);

	/* ---- CSV：timestamp_ms,setpoint,input,pwm,error,p,i,d ---- */
	err = tn.setpoint - ticks;
	speed_get_gains(&kp, &ki, &kd);

	uart_put_int((int)now);
	uart_putc(',');
	uart_put_int(tn.setpoint);
	uart_putc(',');
	uart_put_int(ticks);
	uart_putc(',');
	uart_put_int(out);
	uart_putc(',');
	uart_put_int(err);
	uart_putc(',');
	put_milli(kp);
	uart_putc(',');
	put_milli(ki);
	uart_putc(',');
	put_milli(kd);
	uart_puts("\r\n");

	/* 打印这几毫秒里编码器可能还在转，顺手补一拍，别丢计数 */
	encoder_update();
}
