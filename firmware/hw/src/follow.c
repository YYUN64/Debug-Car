/**
  * @file    follow.c
  * @brief   八路循迹：差速纠偏、直角反转、六边形和十字计数
  *
  * track_mask() 的 bit0 = X1（最左），bit7 = X8（最右），1 表示压黑线。
  * 全文方向统一为 -1 左、+1 右、0 无方向。
  */

#include "follow.h"
#include "motor.h"
#include "track.h"
#include "hw.h"
#include "regs.h"

#define ISLAND_ENABLE 1

enum {
    PERIOD_MS = 5,
    I2C_FAIL_MS = 100,
    STRAIGHT_PWM = 280,
    PWM_MAX = 860,
    KD_DAMP = 3,
    CROSS_PWM = 380,
    RIGHT_TRIM_STRAIGHT = 18, /* 右轮机械补偿，只用于直行 */
    BOOST_TRIM_EXTRA = 18,
    BOOST_DELTA = 80,
    BOOST_AFTER_MS = 1000,
    CENTER_GAP_MS = 70,

    REV_PWM = 300,
    DRAFT_PWM = 150,
    REV_EXIT_LEFT = 0x10,     /* 左转等 X5，右转等 X4 */
    REV_EXIT_RIGHT = 0x08,
    REV_MIN_EXIT_MS = 30,
    REV_MAX_MS = 500,
    REV_COOL_MS = 150,
    LOST_SIDE_MS = 200,
    CORNER_CLEAR_FRAMES = 5,

    ISLAND_START_CROSSES = 2,
    /* 原车 +520/-200 持续 200ms 约 90°。保持两轮 PWM 差为 720，
     * 先按 200/3 取整到 5ms 周期，实际 30° 需根据地面和电量标定。 */
    JUNCTION_PWM = 360,
    JUNCTION_IN_MS = 65,
    JUNCTION_MS = 130,         /* 下岛 */
    EXIT_OUTER_PWM = 520,
    EXIT_INNER_PWM = -200,
    ISLAND_DOWN_DELAY_MS = 250,
    AFTER_STRAIGHT_UP_MS = 350,
    AFTER_STRAIGHT_UP_PWM = 360,
    AFTER_STRAIGHT_MS = 600,
    AFTER_STRAIGHT_PWM = 540,
    ISLAND_MIN_MS = 2000,
    ISLAND_COOL_MS = 1500,
    ISLAND_CLEAR_MS = 350,
    SEQ_WINDOW_MS = 700,

    CROSS_ENTER_FRAMES = 3,
    CROSS_CLEAR_FRAMES = 10,
    CROSS_STOP_COUNT = 5,
    CENTER = 0x18,             /* X4 | X5 */
    OUTER = 0x81               /* X1 | X8 */
};

static struct {
    int running, finished;
    uint32_t started_at, last_tick, lap_ms;
    int i2c_failed;
    uint32_t i2c_failed_at;

    int left, right, curve_mode, curve_in_cnt, curve_out_cnt;
    int previous_error, derivative, pd_valid;
    uint32_t center_since, center_lost_at;
    int center_ok;
    int pending_side, rev_side, centered_run;
    uint32_t last_side_at, rev_started, rev_cool_until;

    int cross_run, cross_latched, cross_clear, crosses, cross_total;
    int cross_lock, narrow_run;

    int islands_up, in_island, island_side;
    uint32_t island_since, exit_cool_until;
    unsigned exit_seen;
    uint32_t exit_started;
    int need_clear;
    uint32_t clear_since;
    int junction_active;
    uint32_t junction_start, junction_until, straight_until;
} state;

static void beep(uint32_t duration)
{
    GPIOC->BRR = 1U << 13;
    delay_ms(duration);
    GPIOC->BSRR = 1U << 13;
}

/* 反转和结束反转都当拍切换，避免斜率限制把定时转弯拖长。 */
static void pivot(int side, int pwm)
{
    state.pd_valid = 0;
    motor_set(side * pwm, -side * pwm);
}

static void reset_boost(void)
{
    state.center_ok = 0;
    state.center_lost_at = 0;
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
    led1_set(0);
    led2_set(0);
    state.running = 0;
    motor_stop();
}

int follow_running(void) { return state.running; }
int follow_finished(void) { return state.finished; }
int follow_lap_ms(void) { return (int)state.lap_ms; }

static void start_junction(uint32_t now, int entering)
{
    state.in_island = entering;
    state.exit_seen = 0;
    state.cross_latched = 0;
    state.cross_clear = 0;
    state.pending_side = 0;
    state.pd_valid = 0;
    reset_boost();
    if (entering) {
        state.islands_up++;
        state.island_since = now;
    }
    else {
        state.exit_cool_until = now + ISLAND_COOL_MS;
        state.need_clear = 1;
        state.clear_since = 0;
    }
    state.junction_start = now + (entering ? 0 : ISLAND_DOWN_DELAY_MS);
    state.junction_until = state.junction_start + (entering ? JUNCTION_IN_MS : JUNCTION_MS);
    state.straight_until = state.junction_until
                         + (entering ? AFTER_STRAIGHT_UP_MS : AFTER_STRAIGHT_MS);
    state.junction_active = 1;
    led1_set(entering);
}

/* 上下岛期间锁定方向，传感器扫过其它支线也不改向。 */
static int drive_junction(uint32_t now)
{
    if (!state.junction_active) return 0;
    if ((int32_t)(state.straight_until - now) <= 0) {
        state.junction_active = 0;
        return 0;
    }

    if ((int32_t)(now - state.junction_start) < 0) {
        motor_set(STRAIGHT_PWM, STRAIGHT_PWM + RIGHT_TRIM_STRAIGHT);
    }
    else if ((int32_t)(state.junction_until - now) > 0) {
        if (state.in_island) pivot(state.island_side, JUNCTION_PWM);
        else if (state.island_side > 0) motor_set(EXIT_OUTER_PWM, EXIT_INNER_PWM);
        else motor_set(EXIT_INNER_PWM, EXIT_OUTER_PWM);
    }
    else {
        int sp = state.in_island ? AFTER_STRAIGHT_UP_PWM : AFTER_STRAIGHT_PWM;
        motor_set(sp, sp + RIGHT_TRIM_STRAIGHT);
    }
    return 1;
}

/* 十字优先。宽黑立即锁定，X2+X7 连续三帧才锁定和计数。 */
static void update_cross(uint32_t now, int cross, int count)
{
    int narrow = count > 0 && count <= 2;

    if (cross) {
        if (state.cross_run < CROSS_ENTER_FRAMES) state.cross_run++;
    }
    else {
        state.cross_run = 0;
    }

    if (count >= 6 || state.cross_run >= CROSS_ENTER_FRAMES) {
        state.cross_lock = 1;
        state.narrow_run = 0;
        state.pending_side = 0;
        if (state.rev_side) {
            state.rev_side = 0;
            state.rev_cool_until = now + REV_COOL_MS;
        }
    }
    else if (state.cross_lock) {
        if (!narrow || cross) state.narrow_run = 0;
        else if (++state.narrow_run >= 5) state.cross_lock = 0;
    }

    if (state.cross_run >= CROSS_ENTER_FRAMES && !state.cross_latched) {
        state.cross_latched = 1;
        state.cross_total++;
        led2_set(state.cross_total >= ISLAND_START_CROSSES);
        /* 两个岛都走完后才计终点十字。 */
        if (state.islands_up >= 2 && !state.need_clear
            && (int32_t)(state.exit_cool_until - now) <= 0
            && ++state.crosses >= CROSS_STOP_COUNT) {
            state.finished = 1;
            state.lap_ms = now - state.started_at;
            follow_stop();
            beep(300);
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

static void update_center(uint32_t now, unsigned m)
{
    if (m & CENTER) {
        if (!state.center_ok) {
            if (!state.center_lost_at || now - state.center_lost_at >= CENTER_GAP_MS) {
                state.center_since = now;
            }
            state.center_ok = 1;
        }
    }
    else {
        if (state.center_ok) {
            state.center_ok = 0;
            state.center_lost_at = now;
        }
    }
}

/* 上岛要求外沿与中线同时压黑。连续的 X1~X4 / X5~X8 是直角宽带，
 * 两段之间至少有一路白才是分支。两端同时压黑时不猜方向。 */
static int island_entry(unsigned m)
{
    if (!(m & CENTER)) return 0;
    if ((m & OUTER) == 0x01U && (m & 0x0FU) != 0x0FU) return -1;
    if ((m & OUTER) == 0x80U && (m & 0xF0U) != 0xF0U) return 1;
    return 0;
}

/* 右岛出口按 X1 起始收齐 X1~X3，左岛镜像为 X8 起始收齐 X8~X6。 */
static int island_exit(uint32_t now, unsigned m)
{
    unsigned outer = state.island_side > 0 ? 0x01U : 0x80U;
    unsigned mask = state.island_side > 0 ? 0x07U : 0xE0U;

    if (now - state.island_since < ISLAND_MIN_MS) return 0;
    if (state.exit_seen && now - state.exit_started > SEQ_WINDOW_MS) {
        state.exit_seen = 0;
    }
    if (!state.exit_seen) {
        if (!(m & outer)) return 0;
        state.exit_started = now;
    }
    state.exit_seen |= m & mask;
    return state.exit_seen == mask;
}

/* 岛上顶点与普通直角共用反转逻辑。先登记方向，只有有效的全灭帧能起转。 */
static int drive_corner(uint32_t now, unsigned m, int count)
{
    if (state.rev_side) {
        unsigned exit_bit = state.rev_side < 0 ? REV_EXIT_LEFT : REV_EXIT_RIGHT;
        uint32_t elapsed = now - state.rev_started;

        /* 起转时八路已全灭，退出探头重新压线且线变窄才算转正。 */
        if (elapsed < REV_MAX_MS
            && (elapsed < REV_MIN_EXIT_MS || !(m & exit_bit) || count > 3)) {
            pivot(state.rev_side, REV_PWM);
            return 1;
        }
        state.rev_side = 0;
        state.rev_cool_until = now + REV_COOL_MS;
        reset_boost();
        return 0;
    }

    if (state.cross_lock || state.need_clear || state.exit_seen
        || (int32_t)(state.rev_cool_until - now) > 0) {
        state.pending_side = 0;
        return 0;
    }

    if (m != CENTER) state.centered_run = 0;
    if ((m & OUTER) == OUTER) {
        state.pending_side = 0;
    }
    else if (m & OUTER) {
        state.pending_side = (m & 0x01U) ? -1 : 1;
        state.last_side_at = now;
    }
    else if (state.pending_side && (now - state.last_side_at > LOST_SIDE_MS
             || (m == CENTER && ++state.centered_run >= CORNER_CLEAR_FRAMES))) {
        /* 允许过角时短暂扫过中线，但回正后不能在下一处断路触发旧转向。 */
        state.pending_side = 0;
    }

    if (!state.pending_side) return 0;
    state.pd_valid = 0;
    if (m != 0U) {
        motor_set(DRAFT_PWM, DRAFT_PWM);
        return 1;
    }

    state.rev_side = state.pending_side;
    state.pending_side = 0;
    state.rev_started = now;
    pivot(state.rev_side, REV_PWM);
    return 1;
}

void follow_tick(int ms)
{
    uint32_t now;
    unsigned m;
    int count = 0, sum = 0;
    int cross, i;

    (void)ms;  /* OLED 回调传 0，统一用实际时间调度。 */
    if (!state.running || state.finished) return;
    now = millis();
    if (now - state.last_tick < PERIOD_MS) return;
    state.last_tick = now;

    m = (unsigned)track_mask() & 0xFFU;
    if (!track_ok()) {
        /* I2C 失败也会读到 0，不能当成直角所需的全灭帧。 */
        state.pd_valid = 0;
        state.cross_run = 0;
        state.cross_clear = 0;
        state.narrow_run = 0;
        state.clear_since = 0;
        reset_boost();
        if (!state.i2c_failed) {
            state.i2c_failed = 1;
            state.i2c_failed_at = now;
        }
        if (now - state.i2c_failed_at >= I2C_FAIL_MS) follow_stop();
        else if (state.junction_active) drive_junction(now); /* 定时转向仍按时结束 */
        return;
    }
    state.i2c_failed = 0;
    if (drive_junction(now)) return;

    for (i = 0; i < 8; ++i) {
        if (m & (1U << i)) {
            ++count;
            sum += 20 * i - 70;
        }
    }

    cross = count >= 6 || (m & 0x42U) == 0x42U;
    if (!state.in_island) {
        update_cross(now, cross, count);
        if (!state.running) return;
    }
    update_center(now, m);

    if (state.need_clear) {
        if (state.cross_lock || count > 3 || !(m & CENTER)) {
            state.clear_since = 0;
        }
        else {
            if (!state.clear_since) state.clear_since = now;
            if (now - state.clear_since >= ISLAND_CLEAR_MS) state.need_clear = 0;
        }
    }

    if ((count >= 6 || (!state.in_island && cross)) && !state.rev_side) {
        /* 弱十字去抖期间不抢转，岛内宽黑也不能直接凑齐出口三个探头。 */
        state.pending_side = 0;
        state.pd_valid = 0;
        motor_set(CROSS_PWM, CROSS_PWM);
        return;
    }

    if (ISLAND_ENABLE && !state.rev_side) {
        if (state.in_island) {
            if (island_exit(now, m)) {
                start_junction(now, 0);
                drive_junction(now);
                return;
            }
        }
        else if (!state.cross_lock && !state.need_clear
                 && state.cross_total >= ISLAND_START_CROSSES
                 && (int32_t)(state.exit_cool_until - now) <= 0
                 && (int32_t)(state.rev_cool_until - now) <= 0) {
            int side = island_entry(m);
            if (side) {
                state.island_side = side;
                start_junction(now, 1);
                drive_junction(now);
                return;
            }
        }
    }

    if (drive_corner(now, m, count)) return;

    if (count == 0) {
        state.pd_valid = 0;
        motor_set(STRAIGHT_PWM, STRAIGHT_PWM);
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

    motor_set(state.left, state.right);
}
