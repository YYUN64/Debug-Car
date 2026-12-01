#include "follow.h"
#include "motor.h"
#include "track.h"
#include "usart.h"
#include "encoder.h"
#include "hw.h"
#include "regs.h"

enum State { TRACK, TURN, CROSS, LOST, STOP };
enum TurnKind { CORNER, RING_ENTER, RING_EXIT };

#define TURN_MIN_MS       40
#define TURN_MAX_MS      350
#define EXIT_MAX_MS      500
#define CROSS_MAX_MS     250
#define WIDE_PROBE_MS     30
#define GAP_MAX_MS       900
#define SEARCH_MS        250
#define TRIM_PCT          4    /* 实测左轮慢 2~5%，正转时补上 */
#define RING_LAP_COUNTS 23000  /* 暂定一圈计数，需用实车日志标定 */
#define RING_MAX_MS     30000  /* 环内总时限：车速慢时一圈要 20s+，8s 会在半路强行出环 */
#define RING_COOLDOWN_MS 1500

static struct {
	enum State state;
	enum TurnKind kind;
	int running, finished;
	int cross_count, cross_lock, wide_run, narrow_run;
	int left_run, right_run, fork_run, fork_dir;
	int center_run, center_ms, zero_run;
	int last_pos, left, right, bias;
	int turn_dir, trigger, released;
	int gap, search_dir;
	int in_ring, ring_armed, entry_dir, ring_lc, ring_rc;
	int ring_cooling;
	uint32_t lap_start, lap_ms, entered, logged;
	uint32_t ring_start, ring_left_at, wide_start;
	uint32_t corner_cool;
} f;

static int clamp(int value, int low, int high) {
	if (value < low) return low;
	if (value > high) return high;
	return value;
}

static void enter(enum State state, uint32_t now) {
	if (state == TRACK && f.kind == CORNER) f.corner_cool = now + 40;
	f.state = state;
	f.entered = now;
	f.center_run = 0;
	f.center_ms = 0;
	f.zero_run = 0;
	f.left_run = 0;
	f.right_run = 0;
	f.fork_run = 0;
	f.last_pos = 0;
}

static void begin_turn(enum TurnKind kind, int dir, int mask, uint32_t now) {
	f.kind = kind;
	f.turn_dir = dir;
	f.trigger = mask;
	f.released = 0;
	f.bias = dir;
	if (kind == RING_ENTER) {
		f.entry_dir = dir;
		f.ring_lc = encoder_left();
		f.ring_rc = encoder_right();
		f.ring_start = now;
	}
	enter(TURN, now);
}

static void begin_lost(int gap, uint32_t now) {
	f.gap = gap;
	f.search_dir = f.bias < 0 ? -1 : 1;
	enter(LOST, now);
}

static void leave_ring(uint32_t now) {
	f.in_ring = 0;
	f.ring_armed = 0;
	f.ring_cooling = 1;
	f.ring_left_at = now;
	/* 出环动作可能仍压着挂接点，等窄线稳定后再计十字。 */
	f.cross_lock = 1;
	f.narrow_run = 0;
	f.wide_run = 0;
}

static int ring_distance(void) {
	int dl = (int)((unsigned int)encoder_left() - (unsigned int)f.ring_lc);
	int dr = (int)((unsigned int)f.ring_rc - (unsigned int)encoder_right());
	/* 统一前进符号，用宽整数避免双轮计数相加溢出。 */
	return (int)(((int64_t)dl + dr) / 2);
}

static void log_frame(uint32_t now, enum State previous, int mask, int pos, int cnt) {
	if (previous == f.state && now - f.logged < 50) return;
	f.logged = now;
	const int values[] = {
		mask, pos, f.state, f.left, f.right, cnt, encoder_left(),
		encoder_right(), f.in_ring, f.cross_count, (int)now,
		previous, f.kind, f.turn_dir, f.wide_run, f.narrow_run,
		f.in_ring ? ring_distance() : 0
	};
	for (unsigned int i = 0; i < sizeof(values) / sizeof(values[0]); i++) {
		if (i != 0) uart_putc(',');
		uart_put_int(values[i]);
	}
	uart_puts("\r\n");
}

void follow_start(void) {
	/* 裸机链接无 libc，逐字节清空状态。 */
	volatile unsigned char *state_bytes = (volatile unsigned char *)&f;
	for (unsigned int i = 0; i < sizeof(f); i++) state_bytes[i] = 0;
	motor_stop();
	/* PA3 为低电平有效蜂鸣器。 */
	GPIOA->CRL = (GPIOA->CRL & ~(0xFU << 12)) | (0x2U << 12);
	GPIOA->BRR = 1U << 3;
	delay_ms(120);
	GPIOA->BSRR = 1U << 3;
	uart_puts("mask,pos,st,l,r,cnt,lc,rc,ring,x,t_ms,prev,kind,dir,wide,narrow,d_counts\r\n");
	f.lap_start = millis();
	f.logged = f.lap_start;
	/* 若从十字上发车，先离开起步标记。 */
	f.cross_lock = (track_mask() & 17) == 17;
	enter(f.cross_lock ? CROSS : TRACK, f.lap_start);
	f.running = 1;
}

void follow_stop(void) {
	f.running = 0;
	f.state = STOP;
	motor_stop();
}

int follow_running(void) {
	return f.running;
}

int follow_finished(void) {
	return f.finished;
}

int follow_lap_ms(void) {
	return (int)f.lap_ms;
}

void follow_tick(int ms) {
	if (!f.running || f.state == STOP) return;

	uint32_t now = millis();
	uint32_t age = now - f.entered;
	enum State previous = f.state;
	int mask = track_mask();
	int cnt = 0;
	int sum = 0;
	for (int i = 0; i < 5; i++) {
		if (mask & (1 << i)) {
			cnt++;
			sum += i - 2;
		}
	}
	int pos = cnt ? sum * 20 / cnt : 99;
	int wide = (mask & 17) == 17;
	int narrow = cnt > 0 && cnt <= 2 && !wide;
	int centered = narrow && (mask & 4) && pos >= -10 && pos <= 10;
	int close = centered && pos > -5 && pos < 5;
	int gap_ready = f.center_ms >= 50;
	int fork = mask == 15 ? -1 : mask == 30 ? 1 : 0;
	int left = 160;
	int right = 160;

	if (narrow) {
		if (f.narrow_run < 10) f.narrow_run++;
		if (f.narrow_run == 10) f.cross_lock = 0;
	} else {
		f.narrow_run = 0;
	}

	if (!wide || f.cross_lock || f.in_ring) {
		f.wide_run = 0;
	} else {
		if (f.wide_run == 0) f.wide_start = now;
		if (f.wide_run < 3) f.wide_run++;
	}
	f.center_run = centered ? clamp(f.center_run + 1, 0, 5) : 0;
	f.center_ms = close ? clamp(f.center_ms + clamp(ms, 0, 5), 0, 50) : 0;
	f.zero_run = mask == 0 ? clamp(f.zero_run + 1, 0, 2) : 0;
	f.left_run = (mask & 23) == 7 ? clamp(f.left_run + 1, 0, 3) : 0;
	f.right_run = (mask & 29) == 28 ? clamp(f.right_run + 1, 0, 3) : 0;
	f.fork_run = fork == 0 ? 0 : fork == f.fork_dir ? clamp(f.fork_run + 1, 0, 3) : 1;
	f.fork_dir = fork;

	if (f.ring_cooling && now - f.ring_left_at >= RING_COOLDOWN_MS)
		f.ring_cooling = 0;
	if (f.in_ring && f.center_run == 5) f.ring_armed = 1;

	/* 环内总时限独立于普通转弯和找线，避免一直留在环内流程。 */
	if (f.in_ring && now - f.ring_start >= RING_MAX_MS &&
	    !(f.state == TURN && f.kind == RING_EXIT)) {
		begin_turn(RING_EXIT, -f.entry_dir, mask, now);
		goto output;
	}

	switch (f.state) {
	case TRACK:
		if (f.wide_run == 3) {
			f.cross_count++;
			f.cross_lock = 1;
			f.wide_run = 0;
			if (f.cross_count == 5) {
				f.lap_ms = now - f.lap_start;
				f.finished = 1;
				enter(STOP, now);
			} else {
				enter(CROSS, now);
			}
			break;
		}
		if (mask == 0) {
			begin_lost(gap_ready && !f.in_ring, now);
			break;
		}
		/* 暂用四路单侧宽黑标记入口。出环还需反侧特征和一圈里程窗。 */
		if (f.fork_run == 3) {
			if (!f.in_ring && !f.ring_cooling) {
				begin_turn(RING_ENTER, fork, mask, now);
				break;
			}
			if (f.in_ring && f.ring_armed && fork == -f.entry_dir) {
				int distance = ring_distance();
				if (distance >= RING_LAP_COUNTS * 85 / 100 &&
				    distance <= RING_LAP_COUNTS * 115 / 100) {
					begin_turn(RING_EXIT, fork, mask, now);
					break;
				}
			}
		}
		if (wide && now >= f.corner_cool) {
			if (f.wide_run && now - f.wide_start < WIDE_PROBE_MS) {
				left = right = 150;
				break;
			}
			int side = mask & 10;
			int dir = side == 2 ? -1 : side == 8 ? 1 : f.bias;
			if (dir != 0) begin_turn(CORNER, dir, mask, now);
			else begin_lost(0, now);
			break;
		}
		if ((f.left_run == 3 || f.right_run == 3) && now >= f.corner_cool) {
			begin_turn(CORNER, f.left_run == 3 ? -1 : 1, mask, now);
			break;
		}
		if (pos <= -15) f.bias = -1;
		if (pos >= 15) f.bias = 1;
		if (mask == 14) {
			left = f.bias < 0 ? 120 : f.bias > 0 ? 260 : 160;
			right = f.bias < 0 ? 260 : f.bias > 0 ? 120 : 160;
		} else {
			/* 差速 PD 保留每拍 40 的斜率限制。 */
			if (pos > -5 && pos < 5) pos = 0;
			int steer = clamp(pos * 5 + (pos - f.last_pos) * 2, -200, 200);
			int offset = pos < 0 ? -pos : pos;
			int base = clamp(180 - offset * 2, 130, 180);
			left = clamp(clamp(base + steer, 0, 400), f.left - 40, f.left + 40);
			right = clamp(clamp(base - steer, 0, 400), f.right - 40, f.right + 40);
			left = clamp(left, 0, 400);
			right = clamp(right, 0, 400);
			f.last_pos = pos;
		}
		break;

	case TURN:
		if (mask != f.trigger) f.released = 1;
		if (age >= TURN_MIN_MS && f.released && f.center_run >= 3 &&
		    age <= (f.kind == RING_EXIT ? EXIT_MAX_MS : TURN_MAX_MS)) {
			if (f.kind == RING_ENTER) {
				f.in_ring = 1;
				f.ring_armed = 0;
			} else if (f.kind == RING_EXIT) {
				leave_ring(now);
			}
			enter(TRACK, now);
		} else if (age >= (f.kind == RING_EXIT ? EXIT_MAX_MS : TURN_MAX_MS)) {
			/* 出环超时也结束环内流程，接下来继续找线。 */
			if (f.kind == RING_EXIT) leave_ring(now);
			begin_lost(0, now);
		}
		break;

	case CROSS:
		if (f.zero_run >= 2 || (age >= CROSS_MAX_MS && mask == 0)) {
			begin_lost(1, now);
		} else if (f.center_run == 5 || age >= CROSS_MAX_MS ||
			   f.left_run == 3 || f.right_run == 3) {
			/* 离开宽黑后允许已确认的侧向图案接管。 */
			if (f.left_run == 3 || f.right_run == 3)
				begin_turn(CORNER, f.left_run == 3 ? -1 : 1, mask, now);
			else enter(TRACK, now);
		}
		break;

	case LOST:
		if (f.center_run >= 3) {
			enter(TRACK, now);
		} else if (age >= (f.gap ? GAP_MAX_MS : SEARCH_MS)) {
			/* 每段找线都有时限，未接线就开始下一段反向找线。 */
			if (!f.gap) f.search_dir = -f.search_dir;
			f.gap = 0;
			f.entered = now;
		}
		break;

	case STOP:
		break;
	}

output:
	if (f.state == TURN) {
		int outer = f.kind == CORNER ? 380 : 220;
		int inner = f.kind == CORNER ? -220 : 80;
		left = f.turn_dir > 0 ? outer : inner;
		right = f.turn_dir > 0 ? inner : outer;
	} else if (f.state == LOST) {
		left = f.gap || f.search_dir > 0 ? 200 : 60;
		right = f.gap || f.search_dir < 0 ? 200 : 60;
	} else if (f.state == STOP) {
		left = right = 0;
	}
	f.left = left;
	f.right = right;
	/* 左轮慢 4%：只在正常循迹、两轮都正转时补；自转/倒车不补（否则转不圆） */
	if (f.state == TRACK && previous == TRACK && left > 0 && right >= 0) {
		left = left + left * TRIM_PCT / 100;
		if (left > 999) left = 999;
	}

	motor_set(left, right);
	log_frame(now, previous, mask, pos, cnt);
	if (f.state == STOP) {
		GPIOA->BRR = 1U << 3;
		delay_ms(300);
		GPIOA->BSRR = 1U << 3;
	}
}
