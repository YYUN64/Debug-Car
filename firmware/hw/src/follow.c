/**
  ******************************************************************************
  * @file    follow.c
  * @brief   五路灰度循迹：正常差速 + 直角原地转 + 丢线找回 + 环岛（里程出环）
  *
  * 丢线前稳定居中时尝试跨断口；弯中丢线时沿最后的转向找线。
  ******************************************************************************
  */

#include "follow.h"
#include "motor.h"
#include "track.h"
#include "usart.h"
#include "encoder.h"
#include "hw.h"   /* millis / delay_ms */
#include "regs.h" /* GPIOA */

#define TRACK_BASE_SPEED      200     /* 直道基础速度（PWM 满量程 999） */
#define TRACK_MIN_SPEED       130     /* 满舵时的基础速度 */
#define TRACK_KP              5       /* 位置项 */
#define TRACK_KD              2       /* 微分项，抑制左右摆 */
#define TRACK_DEADBAND        5       /* |pos| 小于这个值当正中 */
#define TRACK_STEER_MAX       200     /* 差速上限 */
#define TRACK_SPEED_MAX       380     /* 单轮上限 */
#define TRACK_SLEW_STEP       40      /* 每 5ms 最多变化 40 */

#define ENC_ASSIST            0       /* 1 = 开启编码器阻尼，0 = 关闭 */
#define ENC_K                 1       /* 编码器阻尼系数 */
#define ENC_MAX               80      /* 编码器纠偏量上限 */

#define TRACK_PIVOT_ENTER     40      /* |pos| 到这里进入原地转 */
#define TRACK_PIVOT_EXIT      18      /* 回到这个范围退出原地转 */
#define TRACK_PIVOT_OUTER     320     /* 原地转：外轮 */
#define TRACK_PIVOT_INNER     180     /* 原地转：内轮反转的力度 */

#define TRACK_GAP_CENTER_MS   50      /* 跨断口前至少连续居中这么久 */
#define TRACK_GAP_FORWARD_MS  900     /* 120mm 断口的直行时限 */
#define TRACK_LOST_SEARCH_MS  500     /* 弯中原地找线的时限 */

/* ---------------- 环岛（六边形） ---------------- */
#define RING_ENABLE           0       /* 0 = 不上环岛，遇到四岔口直行通过 */
#define RING_SIDE             1       /* 进环往哪边拐：1=右, -1=左 */
#define RING_ENTER_MS         450     /* 进环拐多久 */
#define RING_EXIT_MS          500     /* 出环拐多久 */
#define RING_TURN_OUTER       220     /* 环岛拐弯：外轮 */
#define RING_TURN_INNER       80      /* 环岛拐弯：内轮 */
#define RING_LAP_COUNTS       23000   /* 一圈的编码器计数（日志标定；0=关） */
#define RING_COOLDOWN_MS      1500    /* 出环后多久不再认岔口 */

static int running = 0;
static int last_pos = 0;
static int lost_ms = 0;
static int centered_ms = 0;
static int last_left = 0;
static int last_right = 0;
static int pivoting = 0;
static int turn_dir = 0;

#if ENC_ASSIST
static int enc_valid = 0;
static int enc_last_left = 0;
static int enc_last_right = 0;
#endif

static int ring_state = 0;
static int ring_turn_ms = 0;
static int ring_turn_dir = 0;
static int ring_cool = 0;
static int ring_l0 = 0;
static int ring_r0 = 0;

static int dbg_ms = 0;

/* 起终点（十字）与圈时 */
static int finished = 0;
static int armed = 0;        /* 已经离开起终点，下次遇到十字才算到达 */
static int clear_cnt = 0;
static uint32_t lap_start = 0;
static uint32_t lap_ms = 0;

/* PA3 有源蜂鸣器，低电平响 */
static void buzzer_init(void) {
	GPIOA->CRL = (GPIOA->CRL & ~(0xFU << 12)) | (0x2U << 12);
	GPIOA->BSRR = (1U << 3);          /* 高电平 = 不响 */
}

static void beep(int ms) {
	GPIOA->BRR = (1U << 3);
	delay_ms((uint32_t)ms);
	GPIOA->BSRR = (1U << 3);
}

static int slew(int now, int target, int step) {
	if (target > now + step) return now + step;
	if (target < now - step) return now - step;
	return target;
}

static void dbg_line(int st, int pos, int l, int r) {
	dbg_ms += 5;
	if (dbg_ms < 50) {
		return;
	}
	dbg_ms = 0;

	uart_put_int(track_mask());
	uart_putc(',');
	uart_put_int(pos);
	uart_putc(',');
	uart_put_int(st);
	uart_putc(',');
	uart_put_int(l);
	uart_putc(',');
	uart_put_int(r);
	uart_putc(',');
	uart_put_int(track_count());
	uart_putc(',');
	uart_put_int(encoder_left());
	uart_putc(',');
	uart_put_int(encoder_right());
	uart_putc(',');
	uart_put_int(ring_state);
	uart_putc('\r');
	uart_putc('\n');
}

/* 原地转：dir > 0 往右转（左轮前进、右轮后退） */
static void pivot(int dir) {
	if (dir > 0) {
		motor_set(TRACK_PIVOT_OUTER, -TRACK_PIVOT_INNER);
	}
	else {
		motor_set(-TRACK_PIVOT_INNER, TRACK_PIVOT_OUTER);
	}
	last_left = 0;
	last_right = 0;
}

/* 环岛缓拐：dir > 0 往右 */
static void ring_turn(int dir) {
	if (dir > 0) {
		motor_set(RING_TURN_OUTER, RING_TURN_INNER);
	}
	else {
		motor_set(RING_TURN_INNER, RING_TURN_OUTER);
	}
	last_left = 0;
	last_right = 0;
}

static int ring_distance(void) {
	int dl = encoder_left() - ring_l0;
	int dr = encoder_right() - ring_r0;

	if (dl < 0) dl = -dl;
	if (dr < 0) dr = -dr;

	return dl + dr;
}

void follow_start(void) {
	running = 1;
#if ENC_ASSIST
	enc_valid = 0;
#endif
	last_pos = 0;
	lost_ms = 0;
	centered_ms = 0;
	last_left = 0;
	last_right = 0;
	pivoting = 0;
	turn_dir = 0;
	ring_state = 0;
	ring_turn_ms = 0;
	ring_turn_dir = 0;
	ring_cool = 0;
	dbg_ms = 0;
	finished = 0;
	armed = 0;
	clear_cnt = 0;
	lap_ms = 0;
	lap_start = millis();
	buzzer_init();
	beep(120);                 /* 发车提示 */
	uart_puts("mask,pos,st,l,r,cnt,lc,rc,ring\r\n");
	motor_stop();
}

void follow_stop(void) {
	running = 0;
	motor_stop();
}

int follow_running(void) {
	return running;
}

int follow_finished(void) {
	return finished;
}

int follow_lap_ms(void) {
	return (int)lap_ms;
}

void follow_tick(int ms) {
	int pos;
	int cnt;
	int steer;
	int base;
	int speed;
	int left;
	int right;
#if ENC_ASSIST
	int enc_prev_valid = enc_valid;

	/* 提前返回的分支不保留采样基准 */
	enc_valid = 0;
#endif

	if (running == 0) {
		return;
	}

	pos = track_position();
	cnt = track_count();

	if (finished == 1) {       /* 已到终点：停住 */
		motor_stop();
		return;
	}

	/* 离开起终点（连续 10 次不到 4 路压线）后才允许判“到达” */
	if (cnt <= 2) {
		clear_cnt++;
		if (clear_cnt >= 10) {
			armed = 1;
		}
	}
	else {
		clear_cnt = 0;
	}

	/* 回到起终点：十字（>=4 路压线）且已经离开过 */
	if (armed == 1 && cnt >= 4) {
		motor_stop();
		lap_ms = millis() - lap_start;
		finished = 1;
		beep(300);             /* 到达提示 */
		return;
	}

	if (ring_cool > 0) {
		ring_cool -= ms;
	}

	/* ---------- 环岛拐弯中 ---------- */
	if (ring_turn_ms > 0) {
		ring_turn_ms -= ms;
		ring_turn(ring_turn_dir);
		dbg_line(2, pos, RING_TURN_OUTER, RING_TURN_INNER);
		return;
	}

	/* ---------- 丢线：根据丢线前的轨迹跨断口或转向找线 ---------- */
	if (pos == 99) {
		lost_ms += ms;

		if (centered_ms >= TRACK_GAP_CENTER_MS && lost_ms < TRACK_GAP_FORWARD_MS) {
			last_left = TRACK_BASE_SPEED;
			last_right = TRACK_BASE_SPEED;
			motor_set(last_left, last_right);
		}
		else if (centered_ms < TRACK_GAP_CENTER_MS &&
		         turn_dir != 0 && lost_ms < TRACK_LOST_SEARCH_MS) {
			pivot(turn_dir);
		}
		else {
			follow_stop();
		}

		dbg_line(3, pos, -1, -1);
		return;
	}

	lost_ms = 0;

	/* ---------- 四岔口 / 六边形挂接点 ---------- */
	if (cnt >= 4 && RING_ENABLE == 1) {
		/* 进环：第一次遇到岔口 */
		if (ring_state == 0 && ring_cool == 0) {
			ring_state = 1;
			ring_l0 = encoder_left();
			ring_r0 = encoder_right();
			ring_turn_ms = RING_ENTER_MS;
			ring_turn_dir = RING_SIDE;
			dbg_line(2, pos, RING_TURN_OUTER, RING_TURN_INNER);
			return;
		}

		/* 出环：已经绕够一圈里程 */
		if (ring_state == 1 && RING_LAP_COUNTS > 0 && ring_distance() >= RING_LAP_COUNTS) {
			ring_state = 0;
			ring_cool = RING_COOLDOWN_MS;
			ring_turn_ms = RING_EXIT_MS;
			ring_turn_dir = RING_SIDE;   /* 进出同侧 */
			dbg_line(2, pos, RING_TURN_OUTER, RING_TURN_INNER);
			return;
		}

		/* 其它宽黑：按【最外侧两路】判断是拐弯还是十字。
		 *   ｜ 最左黑、最右白 → 线往左走 → 左拐
		 *   ｜ 最右黑、最左白 → 线往右走 → 右拐
		 *   ｜ 两边都黑       → 正对着十字 → 直行
		 *   ｜ 两边都白       → 中线附近，直行
		 */
		last_left = 0;
		last_right = 0;
		{
			int m = track_mask();
			int lb = m & 1;      /* 最左 */
			int rb = m & 16;     /* 最右 */

			if (lb != 0 && rb == 0) {
				motor_set(80, 220);          /* 左拐 */
				dbg_line(4, pos, 80, 220);
			}
			else if (rb != 0 && lb == 0) {
				motor_set(220, 80);          /* 右拐 */
				dbg_line(4, pos, 220, 80);
			}
			else {
				motor_set(160, 160);         /* 十字 / 中线：直行 */
				dbg_line(4, pos, 160, 160);
			}
		}
		return;
	}

	/* 记住最后一次明确偏转的方向（|pos| >= 15 才记） */
	if (pos >= 15)  turn_dir = 1;
	if (pos <= -15) turn_dir = -1;

	/* ---------- 直角：只剩最外侧压线 → 原地转 ---------- */
	if (pos >= TRACK_PIVOT_ENTER)  pivoting = 1;
	if (pos <= -TRACK_PIVOT_ENTER) pivoting = 1;
	if (pos > -TRACK_PIVOT_EXIT && pos < TRACK_PIVOT_EXIT) pivoting = 0;

	if (!pivoting && cnt <= 2 && pos > -TRACK_DEADBAND && pos < TRACK_DEADBAND) {
		if (centered_ms < TRACK_GAP_CENTER_MS) centered_ms += ms;
		if (centered_ms >= TRACK_GAP_CENTER_MS) turn_dir = 0;
	}
	else {
		centered_ms = 0;
	}

	if (pivoting) {
		if (pos >= 0) pivot(1);
		else          pivot(-1);
		last_pos = pos;
		dbg_line(1, pos, 0, 0);
		return;
	}

	/* ---------- 正常循迹 ---------- */
	if (pos > -TRACK_DEADBAND && pos < TRACK_DEADBAND) {
		pos = 0;
	}

	steer = pos * TRACK_KP + (pos - last_pos) * TRACK_KD;
	last_pos = pos;

#if ENC_ASSIST
	int enc_left = encoder_left();
	int enc_right = encoder_right();
	/* 用无符号减法处理回绕，右轮交换减数以统一前进方向 */
	int dl = (int)((unsigned int)enc_left - (unsigned int)enc_last_left);
	int dr = (int)((unsigned int)enc_last_right - (unsigned int)enc_right);

	/* 首次只记基准，双轮清零或单周期计数突跳时跳过纠偏 */
	if (enc_prev_valid && (enc_left != 0 || enc_right != 0) &&
	    dl >= -1024 && dl <= 1024 && dr >= -1024 && dr <= 1024) {
		/* 左轮更快时减小 steer，降低左轮相对速度 */
		int assist = (dr - dl) * ENC_K;

		if (assist > ENC_MAX)  assist = ENC_MAX;
		if (assist < -ENC_MAX) assist = -ENC_MAX;
		steer += assist;
	}
	enc_last_left = enc_left;
	enc_last_right = enc_right;
	enc_valid = 1;
#endif

	if (steer > TRACK_STEER_MAX)  steer = TRACK_STEER_MAX;
	if (steer < -TRACK_STEER_MAX) steer = -TRACK_STEER_MAX;

	/* 偏得越多，基础速度越低 */
	speed = pos;
	if (speed < 0) speed = -speed;
	base = TRACK_BASE_SPEED - speed * 2;
	if (base < TRACK_MIN_SPEED) base = TRACK_MIN_SPEED;

	/* 线偏右（pos > 0）→ 左轮快、右轮慢 */
	left  = base + steer;
	right = base - steer;

	if (left > TRACK_SPEED_MAX)  left = TRACK_SPEED_MAX;
	if (left < 0)                left = 0;
	if (right > TRACK_SPEED_MAX) right = TRACK_SPEED_MAX;
	if (right < 0)               right = 0;

	left  = slew(last_left, left, TRACK_SLEW_STEP);
	right = slew(last_right, right, TRACK_SLEW_STEP);
	last_left = left;
	last_right = right;

	motor_set(left, right);
	dbg_line(5, pos, left, right);   /* 5 = 在环里正常循迹（ring=1 时看这一列） */
}
