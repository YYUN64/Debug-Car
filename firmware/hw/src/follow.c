/**
  ******************************************************************************
  * @file    follow.c
  * @brief   五路灰度循迹：正常差速 + 直角原地转 + 四岔口/六边形闭环
  *
  * 赛道（2026-11-30）：2400 × 3200 mm，线宽 18 mm，最小弯 R300，
  * 有 120°/135°/180°、直角，还有两个“棒棒糖”式的闭环六边形——
  * 它们的顶点接在主路横线上，所以挂接点是个**四岔口**（横线左右 + 六边形两条边）。
  *
  * 六边形进出靠“计时 + 方向”：
  *   第一次遇到四岔口 → 往 RING_SIDE 方向拐进去（RING_ENTER_MS）；
  *   在环里遇到顶点（也是宽黑）→ 当普通弯道走，不算岔口；
  *   绕够 RING_MIN_LAP_MS 之后，再次遇到四岔口 → 往反方向拐出环（RING_EXIT_MS）；
  *   出环后 RING_COOLDOWN_MS 内不再认岔口，防止立刻又拐进去。
  ******************************************************************************
  */

#include "follow.h"
#include "motor.h"
#include "track.h"
#include "usart.h"
#include "encoder.h"

/* ---------------- 速度与转向 ---------------- */
#define TRACK_BASE_SPEED      200
#define TRACK_MIN_SPEED       130
#define TRACK_KP              8
#define TRACK_KD              2
#define TRACK_DEADBAND        5
#define TRACK_STEER_MAX       260
#define TRACK_SPEED_MAX       380
#define TRACK_SLEW_STEP       40

/* ---------------- 直角 ---------------- */
#define TRACK_PIVOT_ENTER     40
#define TRACK_PIVOT_EXIT      18
#define TRACK_PIVOT_OUTER     320
#define TRACK_PIVOT_INNER     180

/* ---------------- 丢线 ---------------- */
#define TRACK_LOST_SEARCH_MS  250
#define TRACK_LOST_STOP_MS    500

/* ---------------- 四岔口 / 六边形闭环 ---------------- */
#define RING_SIDE             1       /* 进环往哪边拐：1=右, -1=左 */
#define RING_ENTER_MS         450     /* 拐进环持续多久 */
#define RING_EXIT_MS          500     /* 拐出环持续多久 */
#define RING_MIN_LAP_MS       2500    /* 至少绕这么久才允许出环 */
#define RING_COOLDOWN_MS      1200    /* 出环后多久不再认岔口 */
#define RING_LAP_COUNTS       0       /* >0 时用“里程”判出环：进环后走了这么多脉冲就出环（0=关，先用日志量） */
#define RING_TURN_PWM         200
#define RING_TURN_INNER       70

/* ---------------- 状态 ---------------- */
static int running = 0;
static int last_pos = 0;
static int lost_ms = 0;
static int last_left = 0;
static int last_right = 0;
static int pivoting = 0;
static int turn_dir = 0;

static int ring_state = 0;      /* 0 = 不在环里，1 = 在环里 */
static int ring_ms = 0;         /* 进环后经过的时间 */
static int ring_turn_ms = 0;    /* 强制拐弯剩余时间 */
static int ring_turn_dir = 0;   /* 强制拐弯方向 */
static int ring_cool = 0;       /* 出环冷却 */
static int ring_l0 = 0;         /* 进环时的左轮计数 */
static int ring_r0 = 0;         /* 进环时的右轮计数 */

static int dbg_ms = 0;

static int slew(int now, int target, int step) {
	if (target > now + step) return now + step;
	if (target < now - step) return now - step;
	return target;
}

/* 每 50ms 打一行：mask,pos,st,l,r,cnt
 *   st: 0=正常 1=原地转 2=环岛拐弯 3=丢线 4=直行通过 5=环内通过 */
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
	uart_put_int(ring_state);
	uart_putc(',');
	uart_put_int(encoder_left());
	uart_putc(',');
	uart_put_int(encoder_right());
	uart_putc('\r');
	uart_putc('\n');
}

/* 原地转：dir > 0 往右 */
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

/* 缓弯拐：dir > 0 往右 */
static void turn_soft(int dir) {
	if (dir > 0) {
		motor_set(RING_TURN_PWM, RING_TURN_INNER);
	}
	else {
		motor_set(RING_TURN_INNER, RING_TURN_PWM);
	}
	last_left = 0;
	last_right = 0;
}

void follow_start(void) {
	running = 1;
	last_pos = 0;
	lost_ms = 0;
	last_left = 0;
	last_right = 0;
	pivoting = 0;
	turn_dir = 0;
	ring_state = 0;
	ring_ms = 0;
	ring_turn_ms = 0;
	ring_turn_dir = 0;
	ring_cool = 0;
	dbg_ms = 0;
	uart_puts("mask,pos,st,l,r,cnt,ring,lc,rc\r\n");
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
	int cnt;
	int steer;
	int base;
	int speed;
	int left;
	int right;

	if (running == 0) {
		return;
	}

	pos = track_position();
	cnt = track_count();

	if (ring_state == 1) {
		ring_ms += ms;
	}
	if (ring_cool > 0) {
		ring_cool -= ms;
	}

	/* ---------- 环岛强制拐弯（进环 / 出环） ---------- */
	if (ring_turn_ms > 0) {
		ring_turn_ms -= ms;
		turn_soft(ring_turn_dir);
		dbg_line(2, pos, ring_turn_dir > 0 ? RING_TURN_PWM : RING_TURN_INNER,
		         ring_turn_dir > 0 ? RING_TURN_INNER : RING_TURN_PWM);
		return;
	}

	/* ---------- 丢线 ---------- */
	if (pos == 99) {
		lost_ms += ms;

		if (lost_ms >= TRACK_LOST_STOP_MS) {
			follow_stop();
			return;
		}

		if (lost_ms < TRACK_LOST_SEARCH_MS) {
			if (turn_dir > 0)      pivot(1);
			else if (turn_dir < 0) pivot(-1);
			else                   motor_stop();
		}
		else {
			motor_set(-150, -150);        /* 倒车找线（慢一点，别看着像倒着跑） */
			last_left = 0;
			last_right = 0;
		}
		dbg_line(3, pos, -1, -1);
		return;
	}

	lost_ms = 0;

	/* ---------- 四岔口：宽黑 ----------
	 * 只有“挂接点”会出现 4 路以上压线；六边形自己的 120° 顶点一般 2~3 路。 */
	if (cnt >= 4) {
		if (ring_state == 0 && ring_cool == 0) {
			ring_state = 1;                       /* 进环 */
			ring_ms = 0;
			ring_l0 = encoder_left();
			ring_r0 = encoder_right();
			ring_turn_ms = RING_ENTER_MS;
			ring_turn_dir = RING_SIDE;
			return;
		}

		if (ring_state == 1 && RING_LAP_COUNTS > 0) {
			int dl = encoder_left() - ring_l0;
			int dr = encoder_right() - ring_r0;
			int dist = (dl < 0 ? -dl : dl) + (dr < 0 ? -dr : dr);
			if (dist >= RING_LAP_COUNTS) {
				ring_state = 0;
				ring_cool = RING_COOLDOWN_MS;
				ring_turn_ms = RING_EXIT_MS;
				ring_turn_dir = RING_SIDE;
				return;
			}
		}

		if (ring_state == 1 && ring_ms >= RING_MIN_LAP_MS) {
			ring_state = 0;                       /* 出环 */
			ring_cool = RING_COOLDOWN_MS;
			ring_turn_ms = RING_EXIT_MS;
			ring_turn_dir = RING_SIDE;   /* 进出同侧：六边形挂在主路一侧，绕回来还得往同一侧拐 */
			return;
		}

		/* 环里还没绕够，或者刚出环：直行通过 */
		last_left = 0;
		last_right = 0;
		motor_set(180, 180);
		dbg_line(4, pos, 180, 180);
		return;
	}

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

	speed = pos;
	if (speed < 0) speed = -speed;
	base = TRACK_BASE_SPEED - speed * 2;
	if (base < TRACK_MIN_SPEED) base = TRACK_MIN_SPEED;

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
	dbg_line(ring_state == 1 ? 5 : 0, pos, left, right);
}
