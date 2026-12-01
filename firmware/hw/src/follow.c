#include <stdint.h>

#include "follow.h"
#include "encoder.h"
#include "hw.h"
#include "motor.h"
#include "track.h"
#include "usart.h"

#ifndef PORT_RING
#define PORT_RING                 0
#endif

#define FOLLOW_OBSERVE_MS         3
#define FOLLOW_CONTROL_MS        36
#define FOLLOW_OBSERVE_JITTER_MS  2
#define CROSS_CONFIRM_MS         12
#define CROSS_CLEAR_MS           30
#define CROSS_EXIT_DRIVE_MS      45
#define CROSS_STOP_COUNT          5

/* 需实车标定：每轮每米计数，右轮归一到左轮尺度后测每 100° 的差分。 */
#define ENC_LEFT_PER_M        13800
#define ENC_RIGHT_PER_M       13800
#define ENC_DIFF_PER_100_DEG   3480
#define DIST_MM(mm) ((mm) * (2 * ENC_LEFT_PER_M) / 1000)
#define YAW_DEG(deg) ((deg) * ENC_DIFF_PER_100_DEG / 100)

/* 需实车标定：PWM 为本车 TIM1 的 0~999 尺度。 */
#define TRACK_BASE_PWM          150
#define TRACK_MIN_PWM            60
#define TRACK_MAX_PWM           290
#define TRACK_LEFT_TRIM_PCT       4
#define TRACK_PID_SCALE        1000
#define TRACK_PID_KP           1300
#define TRACK_PID_KI              2
#define TRACK_PID_KD            200
#define TRACK_PID_I_LIMIT     10000
#define TRACK_SLOWDOWN_PCT       35
#define TRACK_DEADBAND           15
#define FORCE_TRIGGER           100
#define FORCE_CONFIRM_MS          6
#define FORCE_SHOULDER_MS        15
#define FORCE_REJOIN_MS           6
#define FORCE_OUTER_PWM         280
#define FORCE_INNER_PWM          85
#define FORCE_MAX_DEG            90
#define FORCE_MAX_MS           1200
#define RECOVER_STRAIGHT_MS      700

#define GAP_WHITE_MS             12
#define GAP_EDGE_MEMORY_MS      144
#define GAP_APPROACH_MM          50
#define GAP_MAX_MM              180
#define GAP_SCAN_DEG             16
#define GAP_CORNER_DEG           47
#define GAP_ALIGN_DEG             3
#define GAP_ALIGN_KP              8
#define GAP_ALIGN_MIN_PWM       110
#define GAP_STRAIGHT_PWM        110
#define GAP_SCAN_PWM            120
#define GAP_HEADING_TRIM_MAX     65
#define GAP_HEADING_KP            3
#define GAP_SCAN_MAX_MS         900
#define GAP_CROSS_MAX_MS       1600

typedef enum {
	LINE, FORCE, GAP_FIRST, GAP_OTHER, GAP_ALIGN, GAP_CROSS
} FollowPhase;

static uint32_t straight_until = 0;   /* 摆完直走到什么时候 */

static struct {
	int running, finished, crosses, cross_locked;
	int sampled, was_wide, was_narrow, was_center, was_white, cross_active;
	int edge, candidate, last_error, integral, pid_ready;
	int direction, allow_cross, scan_degrees;
	FollowPhase phase;
	uint32_t start, lap, observed, controlled, state_at;
	uint32_t wide_at, last_wide, narrow_at, center_at, white_at, edge_at, candidate_at;
	uint32_t prev_left, prev_right, start_left, start_right;
	int32_t right_remainder, distance, yaw, state_dist, state_yaw, approach;
} run;

static int abs_int(int value) {
	return value < 0 ? -value : value;
}

static int limit(int value, int min, int max) {
	if (value < min) return min;
	if (value > max) return max;
	return value;
}

static void drive(int left, int right) {
	if (!run.running) return;
	if (left > 0 && right > 0)
		left += left * TRACK_LEFT_TRIM_PCT / 100;
	motor_set(limit(left, -TRACK_MAX_PWM, TRACK_MAX_PWM),
	          limit(right, -TRACK_MAX_PWM, TRACK_MAX_PWM));
}

static void halt(const char *reason) {
	follow_stop();
	uart_puts(reason);
}

static void turn(int dir, int inner, int outer) {
	/* 航向和位置均以右转为正。 */
	drive(dir > 0 ? outer : inner, dir > 0 ? inner : outer);
}

static void enter(FollowPhase phase, uint32_t now) {
	run.phase = phase;
	run.state_at = now;
	run.state_dist = run.distance;
	run.state_yaw = run.yaw;
	run.candidate = 0;
	run.pid_ready = 0;
	run.integral = 0;
}

static void resume_straight(uint32_t now) {
	straight_until = now + RECOVER_STRAIGHT_MS;   /* 摆完直走 700ms，不再回头找 */
	enter(LINE, now);
	drive(TRACK_BASE_PWM, TRACK_BASE_PWM);
}


static void sample_encoder(int approach) {
	uint32_t left = (uint32_t)encoder_left();
	uint32_t right = (uint32_t)encoder_right();
	int32_t dl = (int32_t)(left - run.prev_left);
	/* 右轮原始计数前进为负。保留除法余数，避免小增量被反复截掉。 */
	int32_t scaled = (int32_t)(run.prev_right - right) * ENC_LEFT_PER_M +
	                 run.right_remainder;
	int32_t dr = scaled / ENC_RIGHT_PER_M;

	run.prev_left = left;
	run.prev_right = right;
	run.right_remainder = scaled % ENC_RIGHT_PER_M;
	run.distance += dl + dr;
	run.yaw += dl - dr;
	if (approach && dl > 0 && dr > 0)
		run.approach = limit(run.approach + dl + dr, 0, DIST_MM(GAP_APPROACH_MM));
}

static void line_pid(int error) {
	int correction;
	int base;
	int derivative;

	if (abs_int(error) < TRACK_DEADBAND) error = 0;
	derivative = run.pid_ready ? error - run.last_error : 0;

	run.integral = limit(run.integral + error, -TRACK_PID_I_LIMIT, TRACK_PID_I_LIMIT);
	correction = (TRACK_PID_KP * error + TRACK_PID_KI * run.integral +
	              TRACK_PID_KD * derivative) / TRACK_PID_SCALE;
	base = TRACK_BASE_PWM - abs_int(error) * TRACK_SLOWDOWN_PCT / 100;
	run.last_error = error;
	run.pid_ready = 1;
	drive(limit(base + correction, TRACK_MIN_PWM, TRACK_MAX_PWM),
	      limit(base - correction, TRACK_MIN_PWM, TRACK_MAX_PWM));
}

#if PORT_RING
#define RING_A_EXIT_ARM_MS     11000   /* 大岛：进岛后多久开始允许出岛 */
#define RING_B_EXIT_ARM_MS      7000   /* 小岛：先给估值，车主实测后再改 */
#define RING_ENTRY_DEG            30
#define RING_EXIT_MIN_DEG         16
#define RING_EXIT_MAX_MS         300
#define RING_EXIT_CLEAR_MS       120
#define RING_COOLDOWN_MS         600
#define RING_LOG_MS              100

typedef enum {
	FIND_ENTRY, SELECT_ENTRY, ON_RING, SELECT_EXIT, RING_CLEAR, RING_COOLDOWN
} RoutePhase;

static struct {
	RoutePhase phase;
	int entry_side, fork, logged_fork;
	uint32_t entered_at, exit_ms, since, fork_at, clear_ms, logged_at;
	int32_t yaw;
	RoutePhase logged_phase;
} route;

static int on_main_line(void) {
	return route.phase == FIND_ENTRY || route.phase == RING_COOLDOWN;
}

static void route_enter(RoutePhase phase, uint32_t now) {
	route.phase = phase;
	route.yaw = run.yaw;
	route.since = now;
	route.fork = 0;
}

static int fork_side(int bits) {
	/* 中线连到单侧外探头。两侧同时出现时无法判定方向。 */
	if ((bits & 29) == 28) return 1;
	if ((bits & 23) == 7) return -1;
	return 0;
}

static int confirm_fork(uint32_t now, int side, int continuous) {
	if (!continuous || side != route.fork) {
		route.fork = side;
		route.fork_at = now;
	}
	return side && now - route.fork_at >= CROSS_CONFIRM_MS;
}

static void route_log(uint32_t now, int bits) {
	int fork = fork_side(bits);
	int in_ring = route.phase >= SELECT_ENTRY && route.phase <= SELECT_EXIT;
	uint32_t elapsed = route.entry_side ? now - route.entered_at : 0;

	if (route.phase == RING_CLEAR || route.phase == RING_COOLDOWN)
		elapsed = route.exit_ms;
	if (route.phase == route.logged_phase && fork == route.logged_fork &&
	    now - route.logged_at < RING_LOG_MS) return;
	route.logged_phase = route.phase;
	route.logged_fork = fork;
	route.logged_at = now;
	uart_puts("ring,");
	uart_put_int(in_ring);
	uart_putc(',');
	uart_put_int((int)elapsed);
	uart_putc(',');
	uart_put_int(route.entry_side);
	uart_putc(',');
	uart_put_int(bits);
	uart_puts("\r\n");
}

static int route_step(uint32_t now, int bits, int centered, int continuous) {
	int side = fork_side(bits);
	int32_t yaw = run.yaw - route.yaw;
	uint32_t elapsed = now - route.since;

	switch (route.phase) {
	case FIND_ENTRY:
		if (!confirm_fork(now, side, continuous && run.phase == LINE) ||
		    run.phase != LINE) return 0;
		route.entry_side = side;
		route.entered_at = now;
		route_enter(SELECT_ENTRY, now);
		enter(LINE, now);
		turn(side, TRACK_MIN_PWM, TRACK_BASE_PWM);
		return 1;
	case SELECT_ENTRY:
		if (abs_int(yaw) < YAW_DEG(RING_ENTRY_DEG) && elapsed < FORCE_MAX_MS) {
			turn(route.entry_side, TRACK_MIN_PWM, TRACK_BASE_PWM);
			return 1;
		}
		route_enter(ON_RING, now);
		return 0;
	case ON_RING: {
		uint32_t arm_ms = route.entry_side > 0 ? RING_A_EXIT_ARM_MS : RING_B_EXIT_ARM_MS;
		int exit_fork = side == -route.entry_side;
		int armed = now - route.entered_at >= arm_ms;

		if (confirm_fork(now, armed && exit_fork ? side : 0, continuous)) {
			route_enter(SELECT_EXIT, now);
			enter(LINE, now);
			turn(-route.entry_side, -FORCE_INNER_PWM, FORCE_OUTER_PWM);
			return 1;
		}
		if (exit_fork) {
			/* 等待确认或继续绕行时，保持循迹主线方向。 */
			enter(LINE, now);
			drive(TRACK_BASE_PWM, TRACK_BASE_PWM);
			return 1;
		}
		return 0;
	}
	case SELECT_EXIT: {
		int within_limit = elapsed < RING_EXIT_MAX_MS &&
		                   abs_int(yaw) < YAW_DEG(FORCE_MAX_DEG);
		int rejoined = -route.entry_side * yaw >= YAW_DEG(RING_EXIT_MIN_DEG) &&
		               centered && now - run.center_at >= FORCE_REJOIN_MS;

		if (within_limit && !rejoined) {
			turn(-route.entry_side, -FORCE_INNER_PWM, FORCE_OUTER_PWM);
			return 1;
		}
		route.clear_ms = within_limit ? RING_EXIT_CLEAR_MS : RECOVER_STRAIGHT_MS;
		route.exit_ms = now - route.entered_at;
		route_enter(RING_CLEAR, now);
		run.edge = 0;
		run.approach = 0;
		drive(TRACK_BASE_PWM, TRACK_BASE_PWM);
		return 1;
	}
	case RING_CLEAR:
		if (elapsed < route.clear_ms) {
			drive(TRACK_BASE_PWM, TRACK_BASE_PWM);
			return 1;
		}
		route_enter(RING_COOLDOWN, now);
		return 0;
	case RING_COOLDOWN:
		if (elapsed >= RING_COOLDOWN_MS) {
			route.entry_side = 0;
			route_enter(FIND_ENTRY, now);
		}
		return 0;
	}
	return 0;
}
#else
static int on_main_line(void) {
	return 1;
}
#endif

void follow_start(void) {
	unsigned char *bytes = (unsigned char *)&run;
	unsigned int i;

	for (i = 0; i < sizeof(run); i++) bytes[i] = 0;
	straight_until = 0;
	run.start = millis();
	run.start_left = run.prev_left = (uint32_t)encoder_left();
	run.start_right = run.prev_right = (uint32_t)encoder_right();
#if PORT_RING
	route.entry_side = 0;
	route.logged_phase = FIND_ENTRY;
	route.logged_fork = 0;
	route.logged_at = run.start;
	route_enter(FIND_ENTRY, run.start);
#endif
	motor_stop();
	run.running = 1;
	uart_puts("follow,start\r\n");
#if PORT_RING
	uart_puts("type,ring,ring_ms,entry_side,mask\r\n");
#endif
}

void follow_stop(void) {
	int was_running = run.running;

	run.running = 0;
	motor_stop();
	if (was_running) {
		/* 原始计数，保留右轮反号，便于同时标定比例和接线极性。 */
		uart_puts("enc,");
		uart_put_int((int32_t)((uint32_t)encoder_left() - run.start_left));
		uart_putc(',');
		uart_put_int((int32_t)((uint32_t)encoder_right() - run.start_right));
		uart_puts("\r\n");
	}
}

int follow_running(void) {
	return run.running;
}

int follow_finished(void) {
	return run.finished;
}

int follow_lap_ms(void) {
	return (int)run.lap;
}

static int cross_step(uint32_t now, int wide, int narrow) {
	if (run.cross_locked && narrow && now - run.narrow_at >= CROSS_CLEAR_MS)
		run.cross_locked = 0;
	if (wide && !run.cross_locked && now - run.wide_at >= CROSS_CONFIRM_MS) {
		run.cross_locked = 1;
		run.crosses++;
		if (run.crosses == CROSS_STOP_COUNT) {
			run.lap = now - run.start;
			run.finished = 1;
			halt("finish,5\r\n");
			return 1;
		}
		uart_puts("cross,");
		uart_put_int(run.crosses);
		uart_puts("\r\n");
	}
	/* 离开宽条带后，计数继续锁存，电机直行覆盖有独立时限。 */
	if (wide) run.last_wide = now;
	if (wide || (run.cross_locked && now - run.last_wide < CROSS_EXIT_DRIVE_MS)) {
		if (!run.cross_active) {
			enter(LINE, now);
			run.approach = 0;
			run.edge = 0;
			drive(TRACK_BASE_PWM, TRACK_BASE_PWM);
		}
		run.cross_active = 1;
		return 1;
	}
	run.cross_active = 0;
	return 0;
}

static void start_force(uint32_t now, int dir) {
	enter(FORCE, now);
	run.direction = dir;
	run.edge = dir;
	run.edge_at = now;
	run.approach = 0;
	turn(dir, -FORCE_INNER_PWM, FORCE_OUTER_PWM);
}

static void start_gap(uint32_t now) {
	int edge = now - run.edge_at <= GAP_EDGE_MEMORY_MS ? run.edge : 0;

	run.allow_cross = on_main_line() && !edge && run.approach >= DIST_MM(GAP_APPROACH_MM);
	if (!run.allow_cross && !edge) {
		enter(LINE, now);   /* 不停车：回到循迹继续找 */
		return;
	}
	enter(GAP_FIRST, now);
	run.direction = edge ? edge : 1;
	run.scan_degrees = edge ? GAP_CORNER_DEG : GAP_SCAN_DEG;
	run.approach = 0;
	turn(run.direction, -GAP_SCAN_PWM, GAP_SCAN_PWM);
}

static void recover(uint32_t now, int bits, int error, int centered) {
	int32_t yaw = run.yaw - run.state_yaw;

	if (centered && now - run.center_at >= FORCE_REJOIN_MS) {
		enter(LINE, now);
		run.edge = 0;
		line_pid(error);
		return;
	}
	if (run.phase == FORCE) {
		if (abs_int(yaw) >= YAW_DEG(FORCE_MAX_DEG) || now - run.state_at >= FORCE_MAX_MS)
			resume_straight(now);   /* 强纠偏到限：摆完直接直走 */
		else if (centered) drive(TRACK_MIN_PWM, TRACK_MIN_PWM);
		else turn(run.direction, -FORCE_INNER_PWM, FORCE_OUTER_PWM);
		return;
	}
	if (run.phase == GAP_CROSS) {
		int trim;
		if (run.distance - run.state_dist >= DIST_MM(GAP_MAX_MM) ||
		    abs_int(yaw) >= YAW_DEG(FORCE_MAX_DEG) || now - run.state_at >= GAP_CROSS_MAX_MS) {
			enter(LINE, now);
			return;
		}
		if (bits && !centered && abs_int(error) >= FORCE_TRIGGER) {
			start_force(now, error < 0 ? -1 : 1);
			return;
		}
		trim = limit(-yaw * (100 * GAP_HEADING_KP) / ENC_DIFF_PER_100_DEG,
		             -GAP_HEADING_TRIM_MAX, GAP_HEADING_TRIM_MAX);
		drive(GAP_STRAIGHT_PWM + trim, GAP_STRAIGHT_PWM - trim);
		return;
	}
	/* 只扫一轮，回到入断口航向再直行。各扫描阶段共享一个硬时限。 */
	if (abs_int(yaw) >= YAW_DEG(FORCE_MAX_DEG) || now - run.state_at >= GAP_SCAN_MAX_MS) {
		enter(LINE, now);
		return;
	}
	if (bits && !centered && abs_int(error) >= FORCE_TRIGGER) {
		start_force(now, error < 0 ? -1 : 1);
		return;
	}
	if (centered) {
		drive(TRACK_MIN_PWM, TRACK_MIN_PWM);
		return;
	}
	if (run.phase == GAP_FIRST && run.direction * yaw >= YAW_DEG(run.scan_degrees))
		run.phase = GAP_OTHER;
	if (run.phase == GAP_OTHER && run.direction * yaw <= -YAW_DEG(GAP_SCAN_DEG))
		run.phase = GAP_ALIGN;
	if (run.phase == GAP_ALIGN && abs_int(yaw) <= YAW_DEG(GAP_ALIGN_DEG)) {
		if (!run.allow_cross) {
			enter(LINE, now);
			return;
		}
		enter(GAP_CROSS, now);
		drive(GAP_STRAIGHT_PWM, GAP_STRAIGHT_PWM);
		return;
	}
	if (run.phase == GAP_ALIGN) {
		int pwm = limit(abs_int(yaw) * (100 * GAP_ALIGN_KP) / ENC_DIFF_PER_100_DEG,
		                GAP_ALIGN_MIN_PWM, GAP_SCAN_PWM);
		turn(yaw > 0 ? -1 : 1, -pwm, pwm);
	} else {
		int dir = run.phase == GAP_OTHER ? -run.direction : run.direction;
		turn(dir, -GAP_SCAN_PWM, GAP_SCAN_PWM);
	}
}

void follow_tick(int ms) {
	uint32_t now = millis();
	int bits, count = 0, sum = 0;
	int wide, narrow, centered, error, side, control, i;
	int continuous;
#if PORT_RING
	int route_driving;
#endif

	/* 兼容现有入口。以实测时钟计时，漏采时不补造灰度帧。 */
	(void)ms;
	if (!run.running || (run.sampled && now - run.observed < FOLLOW_OBSERVE_MS)) return;

	bits = track_mask();
	for (i = 0; i < 5; i++) {
		if (bits & (1 << i)) {
			count++;
			sum += i - 2;
		}
	}
	wide = (bits & 17) == 17 && count >= 4;
	narrow = count > 0 && count <= 2;
	centered = (bits & 4) && !(bits & 17) && narrow;
	error = count ? sum * 100 / count : 0;
	continuous = run.sampled && now - run.observed <= FOLLOW_OBSERVE_MS + FOLLOW_OBSERVE_JITTER_MS;
	if (!continuous || !run.was_wide) run.wide_at = now;
	if (!continuous || !run.was_narrow) run.narrow_at = now;
	if (!continuous || !run.was_center) run.center_at = now;
	/* 持续无观测不能延长丢线后的旧输出。 */
	if (!run.was_white) run.white_at = now;
	if (!continuous) run.candidate = 0;
	if (!run.sampled && wide) run.cross_locked = 1;

	control = !run.sampled || now - run.controlled >= FOLLOW_CONTROL_MS;
	/* 每个观测拍都更新转角，保持 PID 的控制周期独立。 */
	sample_encoder(continuous && centered && run.was_center &&
	               run.phase == LINE && !run.cross_active && on_main_line());
	if (control) run.controlled = now;
	run.sampled = 1;
	run.observed = now;
	run.was_wide = wide;
	run.was_narrow = narrow;
	run.was_center = centered;
	run.was_white = !bits;

	/* 摆完的直走窗口先把车带离干扰区。 */
	if (straight_until != 0 && (int32_t)(straight_until - now) > 0) {
		drive(TRACK_BASE_PWM, TRACK_BASE_PWM);
#if PORT_RING
		route.fork = 0;
		route_log(now, bits);
#endif
		return;
	}
	straight_until = 0;
#if PORT_RING
	route_driving = route_step(now, bits, centered, continuous);
	route_log(now, bits);
	if (route_driving) return;
#endif
	if (on_main_line() && cross_step(now, wide, narrow)) return;

	if (run.phase != LINE) {
		recover(now, bits, error, centered);
		return;
	}
	if (!bits) {
		run.candidate = 0;
		if (now - run.white_at >= GAP_WHITE_MS) start_gap(now);
		return;
	}

	if (!centered) run.approach = 0;
	/* 触发强纠偏：只要最外侧任一路压线就转（平均位置 error 会被两路压线摊薄到 ±50，
	 * 达不到原来的 100 门槛，导致拐角里一直走小弯） */
	side = 0;
	if (bits & 1) {
		side = -1;          /* 最左压线 → 线在左 → 左转 */
	}
	else if (bits & 16) {
		side = 1;           /* 最右压线 → 右转 */
	}
	else if (abs_int(error) >= 150) {
		side = error < 0 ? -1 : 1;
	}
	if (side) {
		run.edge = side;
		run.edge_at = now;
	}
	if (side != run.candidate) {
		run.candidate = side;
		run.candidate_at = now;
	}
	if (side && now - run.candidate_at >=
	    (uint32_t)((bits & 4) ? FORCE_SHOULDER_MS : FORCE_CONFIRM_MS)) {
		start_force(now, side);
		return;
	}
	if (control || !run.pid_ready) line_pid(error);
}
