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

#define TRACK_BASE_SPEED      420     /* 直道基础速度（PWM 满量程 999）：160 太低，约等于 1V，电机转不动 */
#define TRACK_MIN_SPEED       330     /* 满舵时的基础速度 */
#define TRACK_KP              2       /* 位置项：5 太大，8 路量化后每跳一格就猛打方向 → 摆头 */
#define TRACK_KD              8       /* 微分项：加大阻尼，抑制震荡 */
#define TRACK_DEADBAND        8       /* 查表模式下不用，保留兼容 */

/* 厂家查表控制（app_irtracking.c）：8 位图案 → 误差 -15..+15 → 差速
 * 官方约定 x=1 表示白底、x=0 表示黑线，误差正 = 线偏右 */
#define TRACK_TABLE_K         22      /* 误差 → 差速（15×22=330，配合基速 420） */
#define TRACK_STEER_MAX       200     /* 差速上限 */
#define TRACK_SPEED_MAX       860     /* 单轮上限 */
#define TRACK_SLEW_STEP       40      /* 每 5ms 最多变化 40 */
#define TRACK_CURVE_POS       30      /* 急弯辅助的最小偏移（单侧内探头的位置）；调小会更早介入 */
#define TRACK_CURVE_BRAKE_STEP 200    /* 急弯内轮每帧最多下降的 PWM；调大可更快收住内轮 */

#define ENC_ASSIST            0       /* 每拍计数差太小（~0.2），这个阻尼实际无效，先关 */
#define ENC_K                 1       /* 编码器阻尼系数 */
#define ENC_MAX               80      /* 编码器纠偏量上限 */

#define TRACK_TRIM_PCT       10

#define TRACK_ARC_INNER      220      /* 强弧线内轮（仍向前） */
#define TRACK_ARC_OUTER      760
#define TRACK_ARC_MS         120      /* 单次上限 120ms，每 5ms 重判 */
#define TRACK_ARC_COOL_MS     30      /* 退出后 30ms 内不再触发同类强弧 */

#define TRACK_PIVOT_ENTER     40      /* |pos| 到这里进入原地转 */
#define TRACK_PIVOT_EXIT      18      /* 回到这个范围退出原地转 */
#define TRACK_PIVOT_OUTER     760     /* 原地转：外轮 */
#define TRACK_PIVOT_INNER     380     /* 原地转：内轮反转的力度 */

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

#define CROSS_STOP_COUNT      5       /* 第几次十字停车（终点） */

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

static int dbg_ms = 0;

/* 起终点（十字）与圈时 */
static int finished = 0;
static int cross_count = 0;   /* 已经过了几个十字 */
static int cross_run = 0;     /* 连续多少帧 5 路全黑（去抖） */
static int cross_pass = 0;    /* 正在通过十字，锁存 */
static int left_run = 0;      /* 连续 123 帧数 */
static int right_run = 0;     /* 连续 345 帧数 */
static int pivot_ms = 0;      /* 定时自转剩余 */
static int pivot_dir = 0;
static uint32_t pivot_cool = 0;   /* 自转结束后这段时间内不许再转 */
static int arc_ms = 0;            /* 强弧线剩余时间 */
static int arc_dir = 0;           /* 强弧线方向：-1 左，+1 右 */
static uint32_t arc_cool = 0;
static int armed = 0;        /* 已经离开起终点，下次遇到十字才算到达 */
static int clear_cnt = 0;
static uint32_t lap_start = 0;
static uint32_t lap_ms = 0;

/* PC13 蜂鸣器：低电平触发，模块自己供电，这里只出电平（PC13 空闲，不用关 JTAG） */
static void buzzer_init(void) {
	GPIOC->CRH = (GPIOC->CRH & ~(0xFU << 20)) | (0x2U << 20);   /* PC13 推挽输出 */
	GPIOC->BSRR = (1U << 13);         /* 高电平 = 不响 */
}

static void beep(int ms) {
	GPIOC->BRR = (1U << 13);          /* 拉低 = 响 */
	delay_ms((uint32_t)ms);
	GPIOC->BSRR = (1U << 13);         /* 拉高 = 停 */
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

/* 把我们的掩码（bit0=X1，1=黑）换成官方约定 W（bit7=X1，1=白） */
static int table_err(int m)
{
	int W = 0;
	int i;
	static int last = 0;

	for (i = 0; i < 8; i++) {
		int black = (m >> i) & 1;
		int white = !black;

		W |= white << (7 - i);
	}

	if (W == 0x07) return -15;          /* X1~X5 黑 */
	if (W == 0xE0) return  15;          /* X4~X8 黑 */
	if ((W & 0xC3) == 0) return 0;      /* 两端白：直行 */

	/* 中间两档加高：原厂给 ±1/±2 偏小，8 路下会先偏很多才纠正 → S 形 */
	if (W == 0xEF) return -3;          /* 只有 X4 */
	if (W == 0xCF) return -5;          /* X3、X4 */
	if (W == 0x9F) return -8;          /* X2、X3 */
	if (W == 0x7F) return -10;         /* 只有 X1 */

	if (W == 0xF7) return  3;          /* 只有 X5 */
	if (W == 0xF3) return  5;          /* X5、X6 */
	if (W == 0xF9) return  8;          /* X6、X7 */
	if (W == 0xFE) return  10;         /* 只有 X8 */

	if (W == 0xE7) return 0;

	return last;                        /* 其它图案：沿用上一次 */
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
	cross_count = 0;
	cross_run = 0;
	cross_pass = 0;
	left_run = 0;
	right_run = 0;
	pivot_ms = 0;
	pivot_cool = 0;
	arc_ms = 0;
	arc_cool = 0;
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



	if (ring_cool > 0) {
		ring_cool -= ms;
	}

	/* ---------- 强弧线：内轮 40 外轮 420，边走边拐 ---------- */
	if (arc_ms > 0) {
		int am = track_mask();
		int ac = 0;
		int ai;
		for (ai = 0; ai < 5; ai++) {
			if (am & (1 << ai)) ac++;
		}

		arc_ms -= ms;

		/* 重新见到中心线（连续 2 帧）或到时限 → 退出强弧 */
		if (ac <= 2 && (am & (8 | 16))) {
			arc_ms = 0;
		}
		if (arc_ms <= 0) arc_cool = millis() + TRACK_ARC_COOL_MS;
		if (arc_dir < 0) motor_set(TRACK_ARC_INNER, TRACK_ARC_OUTER);
		else             motor_set(TRACK_ARC_OUTER, TRACK_ARC_INNER);
		dbg_line(1, pos, TRACK_ARC_INNER, TRACK_ARC_OUTER);
		return;
	}

	/* ---------- 定时自转（直角用） ---------- */
	if (pivot_ms > 0) {
		pivot_ms -= ms;
		if (pivot_ms <= 0) {
			pivot_cool = millis() + 250;   /* 转完歇 250ms，只跑循迹，防止连转 */
		}
		pivot(pivot_dir);
		dbg_line(1, pos, 0, 0);
		return;
	}

	/* ---------- 环岛拐弯中 ---------- */
	if (ring_turn_ms > 0) {
		ring_turn_ms -= ms;
		ring_turn(ring_turn_dir);
		dbg_line(2, pos, RING_TURN_OUTER, RING_TURN_INNER);
		return;
	}

	/* ---------- 全白 = 没有线信息：一直直行，不转向、不扫线 ---------- */
	if (pos == 99) {
		lost_ms += ms;

		last_left = TRACK_BASE_SPEED;
		last_right = TRACK_BASE_SPEED;
		motor_set(last_left, last_right);

		dbg_line(3, pos, last_left, last_right);
		return;
	}

	lost_ms = 0;

	/* ---------- 按【图案】判定（车主给的规则 + Codex 建议的去抖） ----------
	 *   12345 = 最左…最右，压黑线为 1
	 *   5 路全黑（连续 3 帧） → 十字：直行计数，第 CROSS_STOP_COUNT 次停车
	 *   123 / 345 连续 3 帧    → 直角：定时自转 450ms
	 *   1、5 黑                → 大拐弯：定时自转，方向看 2/4，没有就沿用上次偏向
	 *   234 黑                 → 小拐弯：方向沿用上次偏向
	 *   其它                   → PD 循迹
	 */
	{
		int m = track_mask();
		/* 八路：bit0 = X1 最左 … bit7 = X8 最右 */
		int s1 = m & 1;      /* 最左 */
		int s2 = m & 2;
		int s3 = m & 4;
		int s6 = m & 32;
		int s7 = m & 64;
		int s5 = m & 128;    /* 最右（沿用旧名 s5，减少改动） */

		/* --- 八路全黑：模块的“默认/无目标”状态，直行通过，不计十字 --- */
		if (cnt >= 8) {
			last_left = TRACK_BASE_SPEED;
			last_right = TRACK_BASE_SPEED;
			motor_set(last_left, last_right);
			dbg_line(5, pos, last_left, last_right);
			return;
		}

		/* --- 十字：最左、最右【同时】压线才算。
		 *   十字的垂直线横跨整个阵列 → 1、5 都黑；
		 *   六边形挂接点是两条腿分开 → 最外侧不会同时黑，留给转向规则处理。 --- */
		if (s1 && s5 && cnt >= 5) {
			cross_run++;
		}
		else {
			cross_run = 0;
		}

		if (cross_run >= 3 && cross_pass == 0) {
			cross_pass = 1;
			cross_count++;

			if (cross_count >= CROSS_STOP_COUNT) {
				motor_stop();
				lap_ms = millis() - lap_start;
				finished = 1;
				beep(300);
				return;
			}
		}

		/* 先解锁再直行（顺序反了 cross_pass 永远清不掉） */
		if (cnt <= 2) {
			cross_run = 0;
			if (cross_pass == 1) {
				clear_cnt++;
				if (clear_cnt >= 10) {
					cross_pass = 0;
					clear_cnt = 0;
				}
			}
		}

		if (cross_pass == 1 || (s1 && s5 && cnt >= 5)) {
			/* 十字内部 / 进出过渡：一律直行，禁止拐弯判定 */
			last_left = 0;
			last_right = 0;
			motor_set(160, 160);
			dbg_line(4, pos, 160, 160);
			return;
		}

		/* --- 123 / 345：强弧线过弯（内轮仍向前，所以不会原地转圈） --- */
		if (s1 && s2 && s3 && !s5 && millis() >= arc_cool) {   /* X1~X3 黑 → 左 */
			arc_dir = -1;
			arc_ms = TRACK_ARC_MS;
			motor_set(TRACK_ARC_INNER, TRACK_ARC_OUTER);
			dbg_line(1, pos, TRACK_ARC_INNER, TRACK_ARC_OUTER);
			return;
		}
		if (s5 && s7 && s6 && !s1 && millis() >= arc_cool) {   /* X6~X8 黑 → 右 */
			arc_dir = 1;
			arc_ms = TRACK_ARC_MS;
			motor_set(TRACK_ARC_OUTER, TRACK_ARC_INNER);
			dbg_line(1, pos, TRACK_ARC_OUTER, TRACK_ARC_INNER);
			return;
		}

		/* --- 1、5 同时黑（但不是十字）：给一次强差速，不自转 --- */
		if (s1 && s5) {
			if (s2 && !s7) {
				motor_set(60, 300);
			}
			else if (s7 && !s2) {
				motor_set(300, 60);
			}
			else {
				motor_set(200, 200);
			}
			dbg_line(4, pos, 200, 200);
			return;
		}

		/* --- 234 暗：小拐弯，方向沿用上次偏向 --- */
		if ((m & 0x3C) != 0) {   /* 中间四路（X3~X6）有黑 */
			if (turn_dir < 0)      motor_set(120, 260);
			else if (turn_dir > 0) motor_set(260, 120);
			else                   motor_set(200, 200);
			dbg_line(4, pos, 200, 200);
			return;
		}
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
	{
		int mm = track_mask();

		steer = table_err(mm) * TRACK_TABLE_K;   /* 厂家查表控制 */
	}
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

	/* 基础速度：小偏差不减，大偏差才收一点，避免“一上道就慢悠悠” */
	speed = pos;
	if (speed < 0) speed = -speed;
	if (speed > 20) {
		base = TRACK_MIN_SPEED;
	}
	else {
		base = TRACK_BASE_SPEED;
	}

	/* 线偏右（pos > 0）→ 左轮快、右轮慢 */
	left  = base + steer;
	right = base - steer;

	/* 明显偏向一侧时收住内轮，降低进弯速度并缩小转弯半径 */
	if (pos <= -TRACK_CURVE_POS) left = 0;
	if (pos >= TRACK_CURVE_POS)  right = 0;

	if (left > TRACK_SPEED_MAX)  left = TRACK_SPEED_MAX;
	if (left < 0)                left = 0;
	if (right > TRACK_SPEED_MAX) right = TRACK_SPEED_MAX;
	if (right < 0)               right = 0;

	/* 左轮慢 4%：只在两轮都正转时补（自转不补，否则转不圆） */
	if (left > 0 && right > 0) {
		left = left + left * TRACK_TRIM_PCT / 100;
		if (left > TRACK_SPEED_MAX) left = TRACK_SPEED_MAX;
	}

	left  = slew(last_left, left, pos <= -TRACK_CURVE_POS ? TRACK_CURVE_BRAKE_STEP : TRACK_SLEW_STEP);
	right = slew(last_right, right, pos >= TRACK_CURVE_POS ? TRACK_CURVE_BRAKE_STEP : TRACK_SLEW_STEP);
	last_left = left;
	last_right = right;

	motor_set(left, right);
	dbg_line(5, pos, left, right);   /* 5 = 在环里正常循迹（ring=1 时看这一列） */
}
