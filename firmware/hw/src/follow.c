/**
  ******************************************************************************
  * @file    follow.c
  * @brief   五路灰度循迹：正常差速 + 直角原地转 + 丢线找回
  *
  * 赛道：2400 × 3200 mm，线宽 18 mm，最小弯 R300，有 120°/135°/180°，
  * 还有直角（90°）。直角用差速画弧是过不去的，必须让内侧轮反转、原地转。
  *
  * 三种状态：
  *   1) 正常：|pos| < 30，PD 差速 + 转弯降速 + 斜率限制；
  *   2) 直角：|pos| >= 30（只剩最外侧一路压线）→ 原地转（外轮正转、内轮反转）；
  *   3) 丢线：300ms 内按最后方向继续转着找线，超过 300ms 停车。
  ******************************************************************************
  */

#include "follow.h"
#include "motor.h"
#include "track.h"
#include "usart.h"

#define TRACK_BASE_SPEED      200     /* 直道基础速度（PWM 满量程 999） */
#define TRACK_MIN_SPEED       130     /* 满舵时的基础速度 */
#define TRACK_KP              8       /* 位置项 */
#define TRACK_KD              2       /* 微分项，抑制左右摆 */
#define TRACK_DEADBAND        5       /* |pos| 小于这个值当正中 */
#define TRACK_STEER_MAX       260     /* 差速上限 */
#define TRACK_SPEED_MAX       380     /* 单轮上限 */
#define TRACK_SLEW_STEP       40      /* 每 5ms 最多变化 40 */

#define TRACK_PIVOT_ENTER     40      /* |pos| 到这里进入原地转 */
#define TRACK_PIVOT_EXIT      18      /* 回到这个范围退出原地转 */
#define TRACK_PIVOT_OUTER     320     /* 原地转：外轮 */
#define TRACK_PIVOT_INNER     180     /* 原地转：内轮反转的力度 */

#define JUNCTION_BIAS         1       /* 全黑（路口/挂接点）时的偏向：1=偏右, -1=偏左, 0=直行 */
#define JUNCTION_BIAS_PWM   200       /* 偏转时外侧轮 */
#define JUNCTION_BIAS_INNER  90       /* 偏转时内侧轮 */

#define RING_ENABLE           0       /* 1 = 开环岛强制拐（日志显示会误触发，先关） */
#define RING_SIDE             1       /* 分岔往哪边拐：1 = 右，-1 = 左；拐错方向就改这个 */
#define RING_TURN_MS          350     /* 强制拐弯持续多久 */

#define TRACK_LOST_SEARCH_MS  600     /* 丢线后最多找 300ms */
#define TRACK_LOST_STOP_MS    500     /* 超过就停车 */

static int running = 0;
static int last_pos = 0;
static int lost_ms = 0;
static int last_left = 0;
static int last_right = 0;
static int pivoting = 0;
static int turn_dir = 0;
static int ring_ms = 0;
static int dbg_ms = 0;   /* 最后一次明确偏转的方向，扛过“全黑”那一下 */

static int slew(int now, int target, int step) {
	if (target > now + step) return now + step;
	if (target < now - step) return now - step;
	return target;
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

/* 每 50ms 打一行：mask,pos,st,l,r
 *   st: 0=正常 1=原地转 2=环岛强制拐 3=丢线 4=全黑直行 */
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
	uart_putc('\r');
	uart_putc('\n');
}

void follow_start(void) {
	running = 1;
	last_pos = 0;
	lost_ms = 0;
	last_left = 0;
	last_right = 0;
	pivoting = 0;
	turn_dir = 0;
	ring_ms = 0;
	dbg_ms = 0;
	uart_puts("mask,pos,st,l,r\r\n");
	motor_stop();
}

void follow_stop(void) {
	running = 0;
	motor_stop();
}

int follow_running(void) {
	return running;
}

void follow_tick(int ms) {
	int pos;
	int steer;
	int base;
	int speed;
	int left;
	int right;

	if (running == 0) {
		return;
	}

	pos = track_position();

	/* ---------- 丢线：按最后方向找一下，找不到就停 ---------- */
	if (pos == 99) {
		lost_ms += ms;

		if (lost_ms >= TRACK_LOST_STOP_MS) {
			follow_stop();
			return;
		}

		/* 找线分两段：
		 *   0~250ms  按最后方向原地转（线在旁边时能扫到）；
		 *   250~500ms 直线倒车（冲过头时线在后面）；
		 *   之后停车。 */
		if (lost_ms < 250) {
			if (turn_dir > 0) {
				pivot(1);
			}
			else if (turn_dir < 0) {
				pivot(-1);
			}
			else {
				motor_stop();
			}
		}
		else {
			motor_set(-220, -220);
			last_left = 0;
			last_right = 0;
		}
		dbg_line(3, pos, -1, -1);
		return;
	}

	lost_ms = 0;

	/* ---------- 分岔（环岛 / 六边形入口）：强制往一侧拐 ----------
	 * 特征：中间那路没压线，但最左或最右压到了（两股线分开）。
	 * 这时位置会算回 0，车会直着冲过去，所以这里强行拐一段时间。 */
	if (ring_ms > 0) {
		ring_ms -= ms;
		last_left = 0;
		last_right = 0;
		if (RING_SIDE > 0) motor_set(320, 80);
		else               motor_set(80, 320);
		dbg_line(2, -1, 0, 0);
		return;
	}

	if (RING_ENABLE == 1 && (track_mask() & 1) && (track_mask() & 16)) {
		ring_ms = RING_TURN_MS;
		dbg_line(2, -1, 0, 0);
		return;
	}

	/* ---------- 全黑：十字路口 或 直角拐角 ----------
	 * 5 路全黑时算不出方向，先直着慢慢过去（十字要直行），
	 * 不要在这里把 turn_dir 清掉，否则出了黑块就不知道往哪转。 */
	if (track_count() >= 4) {
		last_left = 0;
		last_right = 0;

		if (JUNCTION_BIAS > 0) {
			motor_set(JUNCTION_BIAS_PWM, JUNCTION_BIAS_INNER);
			dbg_line(4, pos, JUNCTION_BIAS_PWM, JUNCTION_BIAS_INNER);
		}
		else if (JUNCTION_BIAS < 0) {
			motor_set(JUNCTION_BIAS_INNER, JUNCTION_BIAS_PWM);
			dbg_line(4, pos, JUNCTION_BIAS_INNER, JUNCTION_BIAS_PWM);
		}
		else {
			motor_set(150, 150);
			dbg_line(4, pos, 150, 150);
		}
		return;
	}

	/* 记住最后一次明确偏转的方向（|pos| >= 15 才记，避免中线抖动） */
	if (pos >= 15)  turn_dir = 1;
	if (pos <= -15) turn_dir = -1;

	/* ---------- 直角：只剩最外侧压线 → 原地转 ---------- */
	if (pos >= TRACK_PIVOT_ENTER)  pivoting = 1;
	if (pos <= -TRACK_PIVOT_ENTER) pivoting = 1;
	if (pos > -TRACK_PIVOT_EXIT && pos < TRACK_PIVOT_EXIT) pivoting = 0;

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
	dbg_line(0, pos, left, right);
}
