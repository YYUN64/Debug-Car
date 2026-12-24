/**
  ******************************************************************************
  * @file    follow.c
  * @brief   循迹控制：小偏差 PD + 大偏差强弧 + 丢线找线
  *
  * 结构（2026-12-05 重构，方案来自 Codex 复核）：
  *   1) 居中/小偏差：PD（KP=2, KD=2，含微分滤波）
  *   2) 偏到外侧：按 blend 比例过渡到"内轮降、外轮升"的强弧（680/140）
  *   3) 丢线：先延续最近弯向 100ms，再左右扫线；重见线立即恢复闭环
  *   4) 十字：X2+X7 或至少 6 路黑，连续 3 帧计数，第 5 次停车
  *
  * 灰度约定：track_mask() bit0 = X1 最左 … bit7 = X8 最右，1 = 压黑线
  * 位置：track_position() 约 ±70（本题按 (20*i-70) 计算）
  ******************************************************************************
  */

#include "follow.h"
#include "motor.h"
#include "track.h"
#include "hw.h"
#include "regs.h"

/* 1 = 启用"上岛/下岛"顺序判据；出问题改成 0 重编，行为就完全回到基准版 */
#define ISLAND_ENABLE 1

enum {
    PERIOD_MS = 5,
    REV_DELAY_MS = 35,      /* 草稿等待（80ms x 0.4m/s ≈ 32mm，冲出去的主要来源） */
    PWM_MAX = 860,
    STRAIGHT_PWM = 280,      /* 直线基速（220 -> 250 -> 280，逐步提） */
    CROSS_PWM = 380,          /* 过十字/宽线：直线段，确认安全，可以快 */


    SLEW_NORMAL = 35,          /* 每 5ms 每轮允许变化的 PWM */
    SLEW_TURN = 85,

    I2C_FAIL_MS = 100,


    JUNCTION_MS = 100,       /* 下岛拐弯：220 右转太过，按上岛比例收到 100 */
    JUNCTION_IN_MS = 130,    /* 上岛拐弯（与下岛 140 不同，按车主要求 +30ms） */
    ISLAND_UP_DELAY_MS = 0,     /* 上岛：序列齐了立即拐（实测这样最丝滑） */
    ISLAND_DOWN_DELAY_MS = 250, /* 下岛：保留 250ms，动它下岛序列就不触发了 */
    ISLAND_START_CROSSES = 2, /* 前两个十字之前不启用岛判据 */
    ISLAND_MIN_MS = 2000,     /* 进岛后至少待 2s 才允许判出岛 */
    ISLAND_COOL_MS = 1500,    /* 出岛后 1.5s 内不再认新入口 */
    ISLAND_CLEAR_MS = 350,    /* 下岛后窄线清场时间（800 会把第二个岛锁死） */
    SEQ_WINDOW_MS = 700,      /* 序列必须在这段时间内走完（高速下放宽） */
    AFTER_STRAIGHT_MS = 600,  /* 拐后强制直行的时长（下岛） */
    AFTER_STRAIGHT_UP_MS = 350, /* 上岛拐后直行的时长（600 太长） */
    AFTER_STRAIGHT_PWM = 540, /* 出岛后那段直线（680 -> 540，速度收一点） */
    AFTER_STRAIGHT_UP_PWM = 360, /* 上岛拐后直行的速度（原来 280 偏慢） */
    JUNCTION_LEFT = 520,     /* 定时拐弯（上/下岛）的左轮，不是岛内差速 */
    JUNCTION_RIGHT = -200,   /* 右拐：右轮反转 */
    ISLAND_TURN_MS = 120,    /* 岛上遇到 X1/X8：差速拐一下，不反转 */
    ISLAND_TURN_FAST = 600,  /* 岛内差速拐的外侧轮（800 会把车切到岛内） */
    ISLAND_TURN_SLOW = 0,    /* 内轮停住 */


    KD_DAMP = 3,             /* 阻尼系数（2 -> 3：多段弯还是晃） */

    /* 反转退出点：线扫到哪一路就停。
     * 原来左转等 X5(0x10)、右转等 X4(0x08)，都在中心另一侧，
     * 车身还有角速度，必然转过头；提前一路，到中线就停。
     * 还想更早：左转 0x04(X3)、右转 0x20(X6)。 */
    REV_EXIT_LEFT  = 0x10,   /* 左转（X1 触发）退到 X5 */
    REV_EXIT_RIGHT = 0x08,   /* 右转（X8 触发）退到 X4 */
    REV_PWM = 300,           /* 原地反转的力度 */
    LOST_SIDE_MS = 200,      /* 全灭后多久内还记得外侧方向（超过就直行） */
    DARK_TURN_MS = 80,       /* 十字锁期间中线连续灭多久，就认定是"被判成十字的直角"，恢复反转 */
    ISLAND_HOLD_MS = 120,    /* 上岛识别保护时间：从 X8 首次出现开始，中间不续期 */
    RIGHT_TRIM_STRAIGHT = 18, /* 直线右轮补偿：12 还不够，加到 18 */
    BOOST_TRIM_EXTRA = 8,     /* 提速时再给右轮多补 8（高 PWM 下右轮更慢） */
    DRAFT_PWM = 150,         /* 草稿等待期的速度（原来 290，白跑 3cm） */
    REV_MIN_EXIT_MS = 30,    /* 起转后多久内不认退出（60 太长，弧线多转 20°） */
    REV_MAX_MS = 500,        /* 硬上限，防止画大圈 */
    REV_COOL_MS = 150,       /* 弧线后冷却（220 太大会吃掉连续右直角） */
    BOOST_DELTA = 80,        /* 长直道提速：两轮各加 80（280 -> 360） */
    BOOST_AFTER_MS = 1000,   /* X4/X5 连续亮多久算长直道（1s） */
    CENTER_GAP_MS = 70,      /* 中间两路短暂灭掉（<70ms）不清零长直道计时（30 太小，直道常抖） */

    CROSS_ENTER_FRAMES = 3,
    CROSS_CLEAR_FRAMES = 10,
    CROSS_STOP_COUNT = 5
};

static struct {
    int running, finished;
    int left, right;
    int curve_mode;      /* 1 = 弯道模式（多边形/缓弯） */
    int curve_in_cnt, curve_out_cnt;
    uint32_t rev_until;      /* 反转保持到什么时候 */
    uint32_t rev_cool_until; /* 弧线结束后这段时间内不再登记新的转弯 */
    int last_side;           /* 最后看到的线在哪边：-1 左 / +1 右 */
    int rev_exit_armed;      /* 退出探头必须先"灭过一次"才允许判到位 */
    uint32_t last_side_at;   /* 最后一次看到 X1/X8 的时刻 */
    uint32_t center_since;   /* X4/X5 连续亮的起点 */
    uint32_t center_lost_at; /* 中间两路灭掉的时刻 */
    uint32_t center_dark_since; /* 中线连续全灭的起点 */
    int center_ok;
    uint32_t rev_started;    /* 这次弧线开始的时刻 */
    int rev_pending;         /* 已提交反转请求，等待执行 */
    uint32_t rev_at;         /* 请求提交时刻 */
    int rev_left, rev_right; /* 提交时锁定的目标速度 */
    int rev_side;            /* +1 = 左轮反转，-1 = 右轮反转 */
    int previous_error, derivative, pd_valid;
    int i2c_failed;
    uint32_t i2c_failed_at;

    int cross_run, cross_latched, cross_clear, crosses;
    int wide_run, wide_latched, wides;   /* 宽线事件（保留，不再用于岛判据） */
    int cross_total;                     /* 已确认的十字个数（岛判据只看它） */
    int islands_up;                      /* 已经上过几个岛 */
    int cross_lock;                      /* 十字锁：宽黑单帧，X2+X7 连续 3 帧 */
    int narrow_run;                      /* 连续窄线帧数，够了才解锁 */
    unsigned prev_mask;           /* 上一拍的灰度，用来找"新亮"的探头 */
    unsigned fresh;               /* 本拍新亮的探头 */
    int seq_state;                /* 上岛识别走到第几步（1~3 收 X8/X7/X6，5 = 识别完成） */
    int dseq_state;               /* 下岛已收集的 X1/X2/X3 位 */
    uint32_t seq_t;               /* 上岛最近一步 / 下岛收集起点 */
    uint32_t straight_until;      /* 拐完之后强制直走到什么时候 */
    uint32_t island_since;        /* 进岛时刻 */
    uint32_t exit_cool_until;     /* 出岛冷却到什么时候 */
    int junction_active;          /* 上下岛脚本运行中（独占电机直到直行结束） */
    uint32_t junction_until;
    uint32_t junction_start;      /* 什么时候真正开始拐 */
    int in_island;                /* 1 = 已经在岛上（上过岛才允许判下岛） */
    int need_clear;               /* 下岛后必须先在窄线上走一段，才允许再上岛 */
    uint32_t island_turn_until;   /* 岛内差速拐弯到什么时候 */
    int island_turn_l, island_turn_r;
    uint32_t clear_since;


    uint32_t started_at, last_tick, lap_ms;
} state;

static int clamp(int value, int lo, int hi)
{
    if (value < lo) return lo;
    if (value > hi) return hi;
    return value;
}


static void beep(uint32_t duration)
{
    GPIOC->BRR = 1U << 13;
    delay_ms(duration);
    GPIOC->BSRR = 1U << 13;
}

static void drive(int left, int right, int step)
{
    left = clamp(left, -PWM_MAX, PWM_MAX);
    right = clamp(right, -PWM_MAX, PWM_MAX);
    state.left += clamp(left - state.left, -step, step);
    state.right += clamp(right - state.right, -step, step);
    motor_set(state.left, state.right);
}

void follow_start(void)
{
    follow_stop();
    {
        unsigned char *p = (unsigned char *)&state;
        unsigned i;

        for (i = 0; i < sizeof(state); i++) {
            p[i] = 0;          /* 不依赖 memset（-ffreestanding 下没有） */
        }
    }
    GPIOC->BSRR = 1U << 13;
    GPIOC->CRH = (GPIOC->CRH & ~(0xFU << 20)) | (0x2U << 20);
    beep(120);
    state.started_at = millis();
    state.last_tick = state.started_at - PERIOD_MS;
    state.running = 1;
}

void follow_stop(void)
{
    state.running = 0;
    state.pd_valid = 0;
    state.left = 0;
    state.right = 0;
    motor_stop();
}

int follow_running(void) { return state.running; }
int follow_finished(void) { return state.finished; }
int follow_lap_ms(void) { return (int)state.lap_ms; }

/* 上下岛脚本独占电机，直到转弯后的直行结束。 */
static int drive_junction(uint32_t now)
{
	if (!state.junction_active) return 0;
	if ((int32_t)(state.straight_until - now) <= 0) {
		state.junction_active = 0;
		return 0;
	}

	state.pd_valid = 0;
	if ((int32_t)(now - state.junction_start) < 0) {
		drive(STRAIGHT_PWM, STRAIGHT_PWM + RIGHT_TRIM_STRAIGHT, SLEW_NORMAL);
	}
	else if ((int32_t)(state.junction_until - now) > 0) {
		drive(JUNCTION_LEFT, JUNCTION_RIGHT, SLEW_TURN);
	}
	else {
		int sp = state.in_island ? AFTER_STRAIGHT_UP_PWM : AFTER_STRAIGHT_PWM;
		drive(sp, sp + RIGHT_TRIM_STRAIGHT, SLEW_NORMAL);
	}
	return 1;
}

void follow_tick(int ms)
{
    uint32_t now;
    uint32_t elapsed;
    unsigned m;
    int count = 0, sum = 0;
    int cross = 0;

    int i;

    (void)ms;  /* OLED 回调传 0，统一用实际时间调度。 */
    if (!state.running || state.finished) return;

    now = millis();
    elapsed = now - state.last_tick;
    if (elapsed < PERIOD_MS) return;
    state.last_tick = now;

    /* 每拍默认恢复"滑行"；只有岛上差速拐那一拍会临时打开短接刹车。
     * 这样任何提前 return 的分支都不会把刹车状态遗留到下一步。 */
    motor_set_brake(0);

    /* 一拍只读一次灰度：fresh、mask、十字判定必须来自同一次读数，
     * 否则两次读数之间跳变会让"新亮"和"十字"对不上。 */
    m = (unsigned)track_mask() & 0xFFU;
    if (!track_ok()) {
        state.pd_valid = 0;
        state.cross_run = 0;
        state.cross_clear = 0;
		state.narrow_run = 0;
		state.wide_run = 0;
		state.clear_since = 0;
		state.center_ok = 0;
		state.center_lost_at = 0;
        if (!state.i2c_failed) {
            state.i2c_failed = 1;
            state.i2c_failed_at = now;
        }
        if (now - state.i2c_failed_at >= I2C_FAIL_MS) follow_stop();
        return;  /* 短暂通信失败保持上一条电机指令。 */
    }
    state.i2c_failed = 0;

#if ISLAND_ENABLE
    unsigned prev = state.prev_mask;
    state.fresh = m & ~prev;
    state.prev_mask = m;
#endif

	if (drive_junction(now)) return;

    for (i = 0; i < 8; ++i) {
        if (m & (1U << i)) {
            ++count;
            sum += 20 * i - 70;
        }
    }

	/* 十字先于反转判断。宽黑单帧锁定，X2+X7 连续 3 帧确认。 */
	if (!state.in_island) {
		int narrow = count > 0 && count <= 2;

		{
			/* 岛口双支线必然同时点亮主线的 X2 和岛线的 X7，
			 * 那正是"弱十字"判据。V 序列走到第 3 步以后（已经在认岛），
			 * 不再把 X2+X7 当十字，否则 cross_lock 会把 seq_state 清零、
			 * 上岛永远走不完。真正的十字一定伴随宽黑（>=6 路）。 */
			int in_vseq = (state.seq_state >= 1
			               && state.cross_total >= ISLAND_START_CROSSES);

			cross = (count >= 6) || (!in_vseq && ((m & 0x42U) == 0x42U));
		}
		if (cross) {
			if (state.cross_run < CROSS_ENTER_FRAMES) state.cross_run++;
		}
		else {
			state.cross_run = 0;
		}

		if (count >= 6 || state.cross_run >= CROSS_ENTER_FRAMES) {
			state.cross_lock = 1;
			state.narrow_run = 0;
			state.rev_pending = 0;
			if (state.rev_until != 0) {
				state.rev_until = 0;
				/* 取消反转时立即收掉倒转轮，后续直行仍按斜率加速。 */
				if (state.left < 0) state.left = 0;
				if (state.right < 0) state.right = 0;
				state.rev_cool_until = now + REV_COOL_MS;
			}
			state.last_side = 0;
			state.seq_state = 0;
		}
		else if (state.cross_lock) {
			if (!narrow || cross) state.narrow_run = 0;
			else if (++state.narrow_run >= 5) state.cross_lock = 0;
		}

		/* 宽线事件只用于启用岛判据。两岛之间仍不计十字。 */
		if (count >= 5 && !state.wide_latched) {
			if (++state.wide_run >= CROSS_ENTER_FRAMES) {
				state.wide_run = 0;
				state.wide_latched = 1;
				state.wides++;
			}
		}
		else {
			state.wide_run = 0;
		}
		if (narrow && !cross) state.wide_latched = 0;

		/* 每确认一个十字记一次：岛判据用它，别用宽线（宽线别处也有）。 */
		if (state.cross_run >= CROSS_ENTER_FRAMES && !state.cross_latched) {
			state.cross_total++;
		}

		if (state.cross_run >= CROSS_ENTER_FRAMES && !state.cross_latched
		    && state.seq_state == 0 && !state.junction_active
		    /* 方案 A：两个岛都上过才允许计终点十字（识别失败时宁可跑圈不结束，
		     * 也不在岛口误停）。原来是 islands_up != 1。 */
		    && state.islands_up >= 2 && !state.need_clear
		    /* 出岛后 1.5s 内不认终点十字：出岛岔口本身就是 X2+X7 宽黑，
		     * 会被当成最后一个十字直接判定跑完（车子在岛口停住）。 */
		    && (int32_t)(state.exit_cool_until - now) <= 0) {
			state.cross_latched = 1;
			if (++state.crosses >= CROSS_STOP_COUNT) {
				state.finished = 1;
				state.lap_ms = now - state.started_at;
				follow_stop();
				beep(300);
				return;
			}
		}

		if (state.cross_latched && narrow && !cross) {
			if (++state.cross_clear >= CROSS_CLEAR_FRAMES) {
				state.cross_latched = 0;
				state.cross_clear = 0;
			}
		}
		else {
			state.cross_clear = 0;
		}
	}

	/* 提前记录中线断续，全灭和其它提前返回的帧也参与计时。 */
	if (m & 0x18U) {
		if (!state.center_ok) {
			if (state.center_lost_at == 0
			    || (now - state.center_lost_at) >= CENTER_GAP_MS) {
				state.center_since = now;
			}
			state.center_ok = 1;
		}
	}
	else if (state.center_ok) {
		state.center_ok = 0;
		state.center_lost_at = now;
	}

	/* 中线连续全灭计时：十字锁下用来兜底恢复"其实是直角"的转弯。 */
	if ((m & 0x18U) == 0U) {
		if (state.center_dark_since == 0) state.center_dark_since = now;
	}
	else {
		state.center_dark_since = 0;
	}

	if ((count >= 6 || state.cross_run >= CROSS_ENTER_FRAMES)
	    && (int32_t)(state.rev_until - now) <= 0 && !state.rev_pending) {
		/* 弱信号去抖期间先直行，避免外侧探头抢转；
		 * 正在反转/等草稿时不打断（1~2 帧的毛刺不能把转弯拽直）。 */
		state.clear_since = 0;
		state.pd_valid = 0;
		drive(CROSS_PWM, CROSS_PWM, SLEW_NORMAL);
		return;
	}

#if ISLAND_ENABLE
	/* 上岛识别：主线 X4/X5 → 右侧支线 X8 出现 → 依次收 X7、X6 →
	 * 三者全灭且只剩 X4/X5 时，说明已经过了岛口，执行上岛脚本。
	 * 识别期间保持左右同速直行，暂停普通循迹和新的直角反转。 */
	if (!state.in_island && !state.cross_lock && !state.need_clear
	    && state.cross_total >= ISLAND_START_CROSSES
	    && (int32_t)(state.exit_cool_until - now) <= 0) {
		/* 中线丢失 / 左侧 X1~X3 出黑 / 正在反转 / 识别超时 → 取消。 */
		/* 只看中线与右侧（X4~X8）：X1~X3 都不参与取消判断。 */
		if (!(m & 0x1FU) || state.rev_pending || state.rev_until ||
		    (state.seq_state && now - state.seq_t >= ISLAND_HOLD_MS)) {
			state.seq_state = 0;
			led1_set(0);
		}
		else {
			/* 起始：上一帧 X6~X8 都灭、中线至少一路亮；现在 X8 亮、X6 灭。 */
			if (!state.seq_state && (prev & 0xE0U) == 0U && (prev & 0x1FU)
			    && (m & 0xA0U) == 0x80U) {
				state.seq_state = 1;
				state.seq_t = now;
			}
			if (state.seq_state == 1 && (m & 0x40U)) state.seq_state = 2;
			if (state.seq_state == 2 && (m & 0x20U)) state.seq_state = 3;

			if (state.seq_state && !(m & 0xE0U)) {
				/* 完成：X6~X8 全灭、中线至少一路还亮（不要求两路同时亮）。 */
				state.seq_state = (state.seq_state == 3
				                   && (m & 0x1FU) != 0U) ? 5 : 0;
			}
			if (state.seq_state >= 1 && state.seq_state <= 3) {
				int sp = clamp((state.left + state.right) / 2,
				               STRAIGHT_PWM, PWM_MAX);

				led1_set(1);          /* 探针：LED1 亮 = 上岛识别进行中 */
				if (m & 0x80U) {
					state.last_side = 1;
					state.last_side_at = now;
				}
				state.pd_valid = 0;
				drive(sp, sp, SLEW_NORMAL);
				return;
			}
		}
	}
	else {
		state.seq_state = 0;
	}
#endif

    /* 中线全灭时，外侧、草稿或全灭兜底可当拍起转。 */
    if ((m & 0x18U) == 0U && !state.in_island
        && (!state.cross_lock
            || (state.center_dark_since != 0
                && (now - state.center_dark_since) >= DARK_TURN_MS))
        && !state.need_clear && state.seq_state != 5
        && (int32_t)(state.rev_until - now) <= 0
        && (int32_t)(state.rev_cool_until - now) <= 0
        && (state.rev_pending || (m & 0x81U) != 0U || count == 0)) {
        int side = 0;

        if ((m & 0x81U) == 0x81U) {
            /* 两侧最外侧同时亮：按线的重心选边，别固定选左。 */
            side = (sum > 0) ? 1 : (sum < 0) ? -1 : 0;
        }
        else if (m & 0x01U) side = -1;
        else if (m & 0x80U) side = 1;
		else if (state.rev_pending) side = -state.rev_side;
		else if (count == 0
		         && (now - state.last_side_at) <= LOST_SIDE_MS) {
			side = state.last_side;      /* 刚看到过外侧才掉头，断路直行 */
		}

        if (side != 0) {
            state.rev_pending = 0;
			state.last_side = side;
			state.last_side_at = now;
            state.rev_until = now + 0x7FFFFFFFU;
            state.rev_exit_armed = 0;
            state.rev_started = now;
            state.pd_valid = 0;
            if (side < 0) {
                state.rev_left = -REV_PWM;
                state.rev_right = REV_PWM;
                state.rev_side = 1;
            }
            else {
                state.rev_left = REV_PWM;
                state.rev_right = -REV_PWM;
                state.rev_side = -1;
            }
        }
    }

	/* V 序列齐了交给上岛，普通草稿到点当拍起转。 */
	if (state.rev_pending && state.seq_state != 5) {
		if ((now - state.rev_at) >= REV_DELAY_MS) {
			state.rev_pending = 0;
			/* 不掐 V 序列：反转期间序列继续观察，两图案才能共存。 */
			state.rev_until = now + 0x7FFFFFFFU;
			state.rev_exit_armed = 0;
			state.rev_started = now;
			state.pd_valid = 0;
		}
		else {
			drive(DRAFT_PWM, DRAFT_PWM, SLEW_NORMAL);
			return;
		}
	}

    /* 反转保持中：左转（X1 触发）转到 X5 亮退出；右转（X8 触发）转到 X4 亮退出 */
    if ((int32_t)(state.rev_until - now) > 0) {
        int exit_bit = (state.rev_side > 0) ? REV_EXIT_LEFT : REV_EXIT_RIGHT;
        int done;

        /* 起转时线常常还是一片宽黑、退出探头本来就亮着（录像里的
         * X6X5 → X5X4X3X2X1 → X4X3X2X1）。必须等它先灭过一次再亮，才算"到位"，
         * 否则 30ms 屏蔽一过就立刻退，车只转一点点就冲出去。 */
        if ((m & (unsigned)exit_bit) == 0U) {
            state.rev_exit_armed = 1;
        }
        /* 还要"线变窄"：转角处进来时是一大片宽黑（X1~X5 全亮），
         * 只看退出探头会一进来就判到位，车只转一点点就恢复直行。 */
        done = (state.rev_exit_armed && (m & (unsigned)exit_bit)
                && count <= 3) ? 1 : 0;

        /* 起转的前 REV_MIN_EXIT_MS 一律不认退出：弧线刚开始时线往往还压在 X4/X5 上，
         * 不屏蔽就会第一帧就"到位"，车只转了一点点。 */
        if ((now - state.rev_started) < REV_MIN_EXIT_MS) {
            done = 0;
        }
        /* 兜底：最多转 500ms，找不到退出点也不能画大圈 */
        if ((now - state.rev_started) >= REV_MAX_MS) {
            done = 1;
        }

        if (done == 0U) {
            /* 反转要瞬发：走斜率的话，外侧轮要从 +360 慢慢降到 -300，
             * 前 100ms 还在往前推——表现就是"直角转弯突然加速"。
             * 只有循迹修正才需要柔和。 */
            drive(state.rev_left, state.rev_right, 1000);
            return;
        }


        state.rev_until = 0;      /* 对侧探头看到线 → 退出反转 */
        state.pd_valid = 0;       /* 原地转过，旧位置作废，微分从零开始 */
        state.rev_cool_until = now + REV_COOL_MS;

        /* 直角转完清零长直道计时：刚出弯的那段不算直道，别立刻提速。 */
        state.center_ok = 0;
        state.center_lost_at = 0;

        /* 反转是靠一侧轮子倒转完成的，退出时车还带着角速度。
         * 立刻朝反方向轻打一下把它刹住（"转正"），再交回循迹。 */
    }

#if ISLAND_ENABLE
    {
        int narrow_center = (count <= 3) && ((m & 0x18U) != 0U);

        /* 岛上宽黑仍参与下岛判定。 */
        if (state.cross_lock && !state.in_island) {
            state.clear_since = 0;
        }
        else {
            /* 下岛序列：X1/X2/X3 都亮过就算（只在岛上判） */
            {
                if (state.in_island
                    && (now - state.island_since) >= ISLAND_MIN_MS) {
                    /* 进岛满 ISLAND_MIN_MS 才开始收：进岛那一下会扫过 X1~X3，
                     * 以 X1 开始收集，X2/X3 用电平集齐。 */
                    if (state.dseq_state != 0
                        && (now - state.seq_t) > SEQ_WINDOW_MS) {
                        state.dseq_state = 0;
                    }
                    if ((m & 0x07U) != 0U
                        && (state.dseq_state != 0 || (m & 0x01U))) {
                        if (state.dseq_state == 0) {
                            state.seq_t = now;
                        }
                        state.dseq_state |= (int)(m & 0x07U);
                    }
                }
                else {
                    state.dseq_state = 0;
                }
            }

            /* 下岛之后要先在窄线上走够一段时间，确认真的离开了岛口，
             * 否则出岛那一刻上岛识别会立刻把车又判成"上岛"。 */
            if (state.need_clear) {
                if (narrow_center) {
                    if (state.clear_since == 0) state.clear_since = now;
                    if ((now - state.clear_since) > ISLAND_CLEAR_MS) {
                        state.need_clear = 0;
                    }
                }
                else {
                    state.clear_since = 0;
                }
            }

            if (!state.in_island) {
                if (!state.need_clear
                    && state.cross_total >= ISLAND_START_CROSSES
                    && (int32_t)(state.exit_cool_until - now) <= 0
                    && state.seq_state == 5) {
                    state.in_island = 1;
                    led2_set(1);          /* 探针：LED2 亮 = 上岛已触发 */
                    state.wide_run = 0;
                    state.islands_up++;
                    state.dseq_state = 0;      /* 进岛那一下会扫过 X1~X3，别当成出岛 */
                    state.cross_latched = 0;
                    state.cross_clear = 0;
                    state.island_since = now;
                    state.seq_state = 0;
                    state.junction_start = now + ISLAND_UP_DELAY_MS;
                    state.junction_until = state.junction_start + JUNCTION_IN_MS;
                    state.straight_until = state.junction_until + AFTER_STRAIGHT_UP_MS;
                    state.junction_active = 1;
                    state.rev_pending = 0;
                    state.rev_until = 0;
                    state.last_side = 0;
                    state.center_ok = 0;
                    state.center_lost_at = 0;
                }
            }
            else {
                if ((now - state.island_since) >= ISLAND_MIN_MS
                    && state.dseq_state == 7) {
                    state.in_island = 0;
                    led2_set(0);          /* 探针：下岛触发，LED2 灭 */
                    state.island_since = 0;
                    state.exit_cool_until = now + ISLAND_COOL_MS;
                    state.need_clear = 1;      /* 必须先离开岛口 */
                    state.cross_latched = 0;
                    state.cross_clear = 0;
                    /* 出岛拐完 300ms 内不许反转：落地那一刻 X4/X5 常是灭的，
                     * 不挡的话"中线全灭立即反转"会立刻把车拉回岛里。 */
                    state.island_turn_until = 0;   /* 锁死：下岛瞬间掐掉残留的差速拐 */
                    state.clear_since = 0;
                    state.seq_state = 0;
                    state.dseq_state = 0;
                    state.junction_start = now + ISLAND_DOWN_DELAY_MS;
                    state.junction_until = state.junction_start + JUNCTION_MS;
                    state.straight_until = state.junction_until + AFTER_STRAIGHT_MS;
                    state.junction_active = 1;
                    state.rev_cool_until = state.junction_until + 300;
                    state.rev_pending = 0;
                    state.rev_until = 0;
                    state.last_side = 0;
                    state.center_ok = 0;
                    state.center_lost_at = 0;
                }
            }
        }

		if (drive_junction(now)) return;

        /* 定时拐弯处理完才允许岛内差速。X1 留给下岛检测。 */
        if (state.in_island
            && !state.need_clear
            && (int32_t)(state.island_turn_until - now) <= 0) {
            /* 岛上只会右转，X1 不参与（X1 留给下岛序列判定）。 */
            if (m & 0xC0U) {                   /* 回到 X8/X7：加 X6 会一直在岛边触发、切进岛内 */
                state.island_turn_l = ISLAND_TURN_FAST;
                state.island_turn_r = ISLAND_TURN_SLOW;
                state.island_turn_until = now + ISLAND_TURN_MS;
            }
        }

        if ((int32_t)(state.island_turn_until - now) > 0) {
            /* 内轮给 0 在 TB6612 上是"滑行"，会被地面拖着继续转；
             * 打开短接刹车，内轮才真的停住。 */
            motor_set_brake(1);
            drive(state.island_turn_l, state.island_turn_r, 1000);  /* 大 step = 瞬发 */
            return;
        }
    }
#endif

	/* 普通直角登记不能被拐后直行提前返回吞掉。 */
	if (!state.in_island && !state.cross_lock && !state.need_clear
	    && (int32_t)(state.rev_cool_until - now) <= 0) {
		int side;

		if ((m & 0x81U) == 0x81U) {
			/* 两侧最外侧同时亮：按重心选边（原来固定选左，右弯就会左转）。 */
			side = (sum > 0) ? 1 : (sum < 0) ? -1 : 0;
		}
		else if (m & 0x01U) side = -1;
		else if (m & 0x80U) side = 1;
		else side = 0;

		/* 只屏蔽可认岛的右侧分离图案，左侧外沿仍可登记。 */
		/* V 序列正在推进时先别抢反转：岛口 X8→X7→X6→X7→X8 要 100ms 左右，
		 * 35ms 就起转会把车拐进岛内。识别一停（>ISLAND_HOLD_MS 没进展）
		 * 就恢复普通直角翻转，避免那个固定位置的直角冲出去。 */
		/* 扫到就记住方向和时间：草稿被"序列扣住"时，后面全灭兜底
		 * （X4/X5 灭 + 200ms 内见过外侧）还要靠它来决定往哪边转。 */
		if (side != 0) {
			state.last_side = side;
			state.last_side_at = now;
		}

		if (side != 0
		    && !(state.seq_state >= 1
		         && (now - state.seq_t) <= ISLAND_HOLD_MS)) {
			state.rev_pending = 1;
			state.rev_at = now;
			state.rev_left = side < 0 ? -REV_PWM : REV_PWM;
			state.rev_right = -state.rev_left;
			state.rev_side = -side;
		}
	}

	if (count == 0) {
		state.pd_valid = 0;
		state.left = STRAIGHT_PWM;
		state.right = STRAIGHT_PWM;
		motor_set(state.left, state.right);
		return;
	}

    /* ---------- 直道 / 弯道模式切换（多边形：先内后外） ----------
     * 居中 = X4 和 X5 都亮；一开始转弯，只会其中一颗亮
     * 入弯：只有 X4 或只有 X5（内侧先偏），连续 2 帧
     * 出弯：X4 和 X5 都亮（回到正中间），连续 5 帧
     */
    {
        int centered = ((m & 0x18U) == 0x18U);
        int inner_off = ((m & 0x18U) != 0U) && !centered;

        if (inner_off) {
            state.curve_out_cnt = 0;
            if (state.curve_in_cnt < 2) {
                state.curve_in_cnt++;
            }
            if (state.curve_in_cnt >= 2) {
                state.curve_mode = 1;
            }
        }
        else {
            state.curve_in_cnt = 0;

            if (centered) {
                if (state.curve_out_cnt < 5) {
                    state.curve_out_cnt++;
                }
                if (state.curve_out_cnt >= 5) {
                    state.curve_mode = 0;
                }
            }
            else {
                state.curve_out_cnt = 0;
            }
        }
    }

    /* 累加量直接加到轮速上，且左右反置：
     *   左侧传感器（X1~X4）→ 加给右轮
     *   右侧传感器（X5~X8）→ 加给左轮
     *   left = 110 + rsum，right = 110 + lsum
     */
    {
        /* 直道参数 */
        static const int k_inc[8]     = { 0, 120, 80, 90, 90, 80, 120, 0 };
        static const int k_dec[8]     = { 0, 60, 80, 0, 0, 80, 60, 0 };
        /* 弯道参数（多边形）：差速更大、内轮让得更多 */
        static const int k_inc_curve[8] = { 0, 180, 120, 120, 120, 120, 180, 0 };
        static const int k_dec_curve[8] = { 0, 80, 100, 40, 40, 100, 80, 0 };
        const int *inc_tab = state.curve_mode ? k_inc_curve : k_inc;
        const int *dec_tab = state.curve_mode ? k_dec_curve : k_dec;
        int lsum = 90;
        int rsum = 90;
        int ldec = 0;
        int rdec = 0;
        int i2;

        for (i2 = 0; i2 < 4; i2++) {
            if (m & (1u << i2)) {
                lsum += inc_tab[i2];
                ldec += dec_tab[i2];
            }
        }
        for (i2 = 4; i2 < 8; i2++) {
            if (m & (1u << i2)) {
                rsum += inc_tab[i2];
                rdec += dec_tab[i2];
            }
        }

		/* 反置：左侧加右轮，右侧加左轮。 */
		{
			int base = state.curve_mode ? STRAIGHT_PWM * 80 / 100 : STRAIGHT_PWM;

			state.left = base + rsum - ldec;
			state.right = base + lsum - rdec;
		}
		if (state.left < 0) state.left = 0;
		if (state.right < 0) state.right = 0;

        /* 直线右轮补偿：两轮都居中时给右轮加一点，抵消右轮略慢。 */
        if ((m & 0x18U) == 0x18U) {
            state.right += RIGHT_TRIM_STRAIGHT;
        }

        /* 长直道提速：两轮同时加同一个量，差速不变。
         * 不放在 base 里，是因为 curve_mode 可能一直挂着，那样永远提速不了。 */
        if (state.center_ok
            && (now - state.center_since) > BOOST_AFTER_MS) {
            state.left  += BOOST_DELTA;
            state.right += BOOST_DELTA + BOOST_TRIM_EXTRA;
        }

        if (state.left > PWM_MAX) state.left = PWM_MAX;
        if (state.right > PWM_MAX) state.right = PWM_MAX;

        /* ---------- 阻尼（补上原 PD 里的 D） ----------
         * 位置量化是 20 一跳，微分必须先滤波，否则全是毛刺。
         * 车往右偏（pos 变大）时，在查表差速之外再压一点右轮，
         * 抑制直线上的蛇形；出直角弯后的残余偏角也靠它吃掉。
         */
        {
            int pos = sum / count;
            int damp;

            if (!state.pd_valid) {
                state.pd_valid = 1;
                state.previous_error = pos;
                state.derivative = 0;
            }
            else {
                state.derivative = (state.derivative * 3
                                    + (pos - state.previous_error)) / 4;
                state.previous_error = pos;
            }

            damp = KD_DAMP * state.derivative;
            if (damp > 60)  damp = 60;
            if (damp < -60) damp = -60;

            state.left += damp;
            state.right -= damp;
            if (state.left < 0)  state.left = 0;
            if (state.right < 0) state.right = 0;
            if (state.left > PWM_MAX)  state.left = PWM_MAX;
            if (state.right > PWM_MAX) state.right = PWM_MAX;
        }

    }

    drive(state.left, state.right, SLEW_NORMAL);
}
