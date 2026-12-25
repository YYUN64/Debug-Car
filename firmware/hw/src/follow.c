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
    STRAIGHT_PWM = 360,
    CENTER_PWM = STRAIGHT_PWM + 180, /* 沿用原直道查表的 90 基值 + 90 中线增量 */
    CENTER_STEP_PWM = 15,     /* X4/X5 单亮，仍用小步纠偏 */
    CENTER_MAX_PWM = 60,
    BEND_STEP_PWM = 50,       /* X3+X4 或 X5+X6 已经明显偏离中线 */
    BEND_MAX_PWM = 200,
    BEND_OUTER_PWM = 240,     /* X3 或 X6 单亮 */
    PWM_MAX = 860,
    KD_DAMP = 3,
    CROSS_PWM = 380,
    RIGHT_TRIM_STRAIGHT = 30, /* 右轮机械补偿，只用于直行 */
    BOOST_TRIM_EXTRA = 18,
    BOOST_DELTA = 80,
    BOOST_AFTER_MS = 1000,
    CENTER_GAP_MS = 70,

    REV_PWM = 360,
    REV_DELAY_MS = 35,        /* 外沿和中线同时压黑时的等待上限 */
    EDGE_PROBE_MS = 10,       /* 主线单侧外沿先亮，短暂等待十字展开 */
    COUNTER_PWM = 180,        /* 回线后沿相反方向给一个小脉冲，抑制过冲 */
    COUNTER_MS = 10,          /* 设为 0 可关闭反打 */
    LOST_REV_MS = 10,         /* 八路连续全灭才按最近方向反转 */
    DRAFT_PWM = 150,
    REV_EXIT_LEFT = 0x10,     /* 左转等 X5，右转等 X4 */
    REV_EXIT_RIGHT = 0x08,
    REV_MIN_EXIT_MS = 30,
    REV_MAX_MS = 500,
    REV_COOL_MS = 150,        /* 岛口和宽黑直角保护 */
    REV_REARM_FRAMES = 5,     /* 连续 X4+X5 约 25ms 后重新允许窄线触发反转 */
    RECOVER_PWM = 420,        /* 出弯未回正时降低基速，保持双轮正转 */
    RECOVER_GAIN = 4,         /* 最外沿时内轮仍有 420 - 4 * 70 = 140 */
    RECOVER_GAP_MS = 30,      /* 出弯扫过外沿短暂全灭，先沿原差速找线 */
    CORNER_CLEAR_FRAMES = 5,

    ISLAND_START_CROSSES = 2,
    /* 原车 +520/-200 持续 200ms 约 90°。保持两轮 PWM 差为 720，
     * 先按 200/3 取整到 5ms 周期，实际 30° 需根据地面和电量标定。 */
    JUNCTION_PWM = 360,
    JUNCTION_IN_MS = 65,
    JUNCTION_OUT_MS = 90,      /* 下岛反转时间 */
    AFTER_STRAIGHT_UP_MS = 350,
    AFTER_STRAIGHT_UP_PWM = 420,
    AFTER_STRAIGHT_MS = 600,
    AFTER_STRAIGHT_PWM = 540,
    ISLAND_MIN_MS = 2000,
    ISLAND_COOL_MS = 1500,
    ISLAND_CLEAR_MS = 350,

    /* 仅用于第一岛出口后的右圆弧。 */
    ARC_PWM = 420,
    ARC_GAIN = 3,              /* 偏移越大，左右轮差速越大 */
    ARC_CENTER_MS = 180,       /* 持续回中后恢复普通循迹 */
    ARC_GAP_MS = 30,           /* 短暂丢线时延续弧线，不立即原地转 */
    ARC_MAX_MS = 2500,         /* 防止异常读数让圆弧控制一直占用电机 */

    CROSS_MIN_BLACK = 7,
    CROSS_CONFIRM_FRAMES = 2,  /* 首帧先直行，下一帧仍满足才锁定并计数 */
    CLOSE_CORNER_FRAMES = 2,   /* 连续窄线 10ms 后，允许明确的单侧直角提前解锁 */
    CROSS_UNLOCK_FRAMES = 5,    /* 其它图案仍需 25ms 窄线 */
    CROSS_CLEAR_FRAMES = 10,
    FINISH_ISLANDS = 2,
    CROSS_STOP_COUNT = 3,
    CENTER = 0x18,             /* X4 | X5 */
    NEAR_CENTER = 0x3C,        /* X3~X6 */
    OUTER = 0x81               /* X1 | X8 */
};

enum { ARC_OFF, ARC_WAIT, ARC_APPROACH, ARC_FOLLOW };

static struct {
    int running, finished;
    uint32_t started_at, last_tick, lap_ms;
    int i2c_failed;
    uint32_t i2c_failed_at;

    int left, right, curve_mode, curve_in_cnt, curve_out_cnt;
    int center_correction;    /* 不含右轮补偿的目标差速，正值右转 */
    int previous_error, derivative, pd_valid;
    uint32_t center_since, center_lost_at;
    int center_ok;
    int pending_side, edge_probe, rev_side, rev_exit_armed, centered_run;
    int counter_side;
    uint32_t counter_until;
    uint32_t pending_since, rev_started, rev_cool_until;
    int recovering, recovery_pos, rearm_run, line_side, lost_side;
    uint32_t lost_since;

    int cross_confirm, cross_latched, cross_clear, crosses, cross_total;
    int cross_lock, narrow_run;

    int islands_completed, island_side;  /* 0 主线，-1 左岛，+1 右岛 */
    uint32_t island_since, exit_cool_until;
    int need_clear;
    uint32_t clear_since;
    int junction_side;
    uint32_t junction_until, straight_until;
    int arc_phase, arc_pos;
    uint32_t arc_started, arc_last_seen, arc_center_since;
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

static void start_junction(uint32_t now, int entering, int side)
{
    state.arc_phase = ARC_OFF;
    state.recovering = 0;
    state.island_side = entering ? side : 0;
    state.junction_side = side;
    state.cross_latched = 0;
    state.cross_clear = 0;
    state.pending_side = 0;
    state.lost_side = state.line_side = 0;
    state.pd_valid = 0;
    reset_boost();
    if (entering) {
        state.island_since = now;
    }
    else {
        state.exit_cool_until = now + ISLAND_COOL_MS;
        state.need_clear = 1;
        state.clear_since = 0;
    }
    state.junction_until = now + (entering ? JUNCTION_IN_MS : JUNCTION_OUT_MS);
    state.straight_until = state.junction_until
                         + (entering ? AFTER_STRAIGHT_UP_MS : AFTER_STRAIGHT_MS);
    led1_set(entering);
}

/* 上下岛期间锁定方向，传感器扫过其它支线也不改向。 */
static int drive_junction(uint32_t now)
{
    if (!state.junction_side) return 0;
    if ((int32_t)(state.straight_until - now) <= 0) {
        state.junction_side = 0;
        /* 下岛转弯和强制直行全部结束，才算完整走完一个岛。 */
        if (!state.island_side) {
            state.islands_completed++;
            if (state.islands_completed == 1) state.arc_phase = ARC_WAIT;
        }
        return 0;
    }

    if ((int32_t)(state.junction_until - now) > 0) {
        pivot(state.junction_side, JUNCTION_PWM);
    }
    else {
        int sp = state.island_side ? AFTER_STRAIGHT_UP_PWM : AFTER_STRAIGHT_PWM;
        motor_set(sp, sp + RIGHT_TRIM_STRAIGHT);
    }
    return 1;
}

static int solid_corner(unsigned m)
{
    return ((m & 0x0FU) == 0x0FU && !(m & 0x80U))
        || ((m & 0xF0U) == 0xF0U && !(m & 0x01U));
}

/* 七路及以上压黑优先直行，连续两帧才锁定和计数。 */
static void update_cross(uint32_t now, unsigned m, int cross, int count)
{
    int narrow = count > 0 && count <= 2;

    if (count >= CROSS_MIN_BLACK) {
        if (state.cross_confirm < CROSS_CONFIRM_FRAMES) state.cross_confirm++;
    }
    else {
        state.cross_confirm = 0;
    }

    if (state.cross_confirm >= CROSS_CONFIRM_FRAMES) {
        state.recovering = 0;
        state.cross_lock = 1;
        state.narrow_run = 0;
        state.pending_side = 0;
        if (state.rev_side) {
            state.rev_side = 0;
            state.rearm_run = 0;
            state.rev_cool_until = now + REV_COOL_MS;
        }
    }
    else if (state.cross_lock) {
        /* 十字后很近的直角会打断窄线计时。只对单侧连续压黑的
         * X1~X4 或 X5~X8 提前放行，十字计数仍由 cross_latched 单独去重。 */
        if (!cross && solid_corner(m) && state.narrow_run >= CLOSE_CORNER_FRAMES) {
            state.cross_lock = 0;
        }
        else if (!narrow || cross) state.narrow_run = 0;
        else if (++state.narrow_run >= CROSS_UNLOCK_FRAMES) state.cross_lock = 0;
    }

    if (state.cross_confirm >= CROSS_CONFIRM_FRAMES && !state.cross_latched) {
        state.cross_latched = 1;
        state.cross_total++;
        led2_set(state.cross_total >= ISLAND_START_CROSSES);
        /* 第二次下岛后立即开始计数，避免出岛冷却吞掉第一个十字。 */
        if (state.islands_completed >= FINISH_ISLANDS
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

/* 上下岛要求外沿与中线同时压黑。连续的 X1~X4 / X5~X8 是直角宽带，
 * 两段之间至少有一路白才是分支。两端同时压黑时不猜方向。 */
static int branch_side(unsigned m)
{
    if (!(m & CENTER)) return 0;
    if ((m & OUTER) == 0x01U && (m & 0x0FU) != 0x0FU) return -1;
    if ((m & OUTER) == 0x80U && (m & 0xF0U) != 0xF0U) return 1;
    return 0;
}

/* 普通循迹与第一岛右弧共用。按重心限制差速，换侧从零开始，
 * 往中线收时立即收小修正量，避免上一拍的大差速把车推过中线。 */
static int near_correction(int pos)
{
    int offset = pos < 0 ? -pos : pos;
    int limit = offset <= 10 ? CENTER_MAX_PWM * offset / 10
              : offset <= 20 ? BEND_MAX_PWM : BEND_OUTER_PWM;
    int step = offset <= 10 ? CENTER_STEP_PWM * offset / 10 : BEND_STEP_PWM;
    int correction = state.center_correction;
    if (pos * correction <= 0) correction = 0;
    correction += pos < 0 ? -step : step;
    if (correction > limit) correction = limit;
    if (correction < -limit) correction = -limit;
    state.center_correction = correction;
    return correction;
}

/* 第一岛后的圆弧是连续窄线。扫到右外沿后按重心走弧，避免 X8
 * 触发直角反转。真直角、十字和分支仍交给各自的判定。 */
static int drive_first_arc(uint32_t now, unsigned m, int count, int sum)
{
    if (state.arc_phase == ARC_OFF) return 0;
    if (state.rev_side || state.cross_lock || solid_corner(m) || branch_side(m)) {
        state.arc_phase = ARC_OFF;
        return 0;
    }
    if (state.arc_phase == ARC_WAIT) {
        /* X6 开始减速，扫到 X7/X8 才确认入弯，轻微偏右不会消耗这次保护。 */
        if (!(m & 0xE0U) || (m & 0x0FU) || count > 3) return 0;
        state.arc_phase = ARC_APPROACH;
        state.arc_started = now;
        state.arc_center_since = 0;
        state.pending_side = state.line_side = state.lost_side = 0;
        state.curve_mode = state.curve_in_cnt = state.curve_out_cnt = 0;
        state.center_correction = 0;
        state.pd_valid = 0;
    }

    if (now - state.arc_started >= ARC_MAX_MS || (m & 0x01U)) {
        state.arc_phase = ARC_OFF;
        return 0;
    }
    reset_boost();
    if (count) {
        if (m & 0xC0U) state.arc_phase = ARC_FOLLOW;
        state.arc_last_seen = now;
        state.arc_pos = sum / count;
        if (!(m & ~NEAR_CENTER)) near_correction(state.arc_pos);
        else state.center_correction = 2 * ARC_GAIN * state.arc_pos;
    }
    else if (now - state.arc_last_seen >= ARC_GAP_MS) {
        /* 真正丢线时把最后的偏移方向交还给原有的丢线反转。 */
        state.arc_phase = ARC_OFF;
        state.line_side = state.arc_pos > 10 ? 1 : state.arc_pos < -10 ? -1 : 0;
        return 0;
    }

    int pos = state.arc_pos;
    int base = ARC_PWM - (pos < 0 ? -pos : pos) / 2;
    if (m && !(m & ~CENTER)) {
        if (!state.arc_center_since) state.arc_center_since = now;
        uint32_t elapsed = now - state.arc_center_since;
        if (elapsed >= ARC_CENTER_MS) {
            state.arc_phase = state.arc_phase == ARC_APPROACH ? ARC_WAIT : ARC_OFF;
            return 0;
        }
        base += (CENTER_PWM - ARC_PWM) * (int)elapsed / ARC_CENTER_MS;
    }
    else {
        state.arc_center_since = 0;
    }
    int turn = state.center_correction / 2;
    motor_set(base + turn, base - turn + RIGHT_TRIM_STRAIGHT);
    return 1;
}

/* 岛上顶点与普通直角共用反转逻辑。区分外侧仍压线和八路全灭。 */
static int drive_corner(uint32_t now, unsigned m, int count, int sum)
{
    int last_side = state.line_side;
    state.line_side = 0;
    if (m) state.lost_side = 0;  /* 重新见线，取消尚未执行的丢线反转 */

    if (state.rev_side) {
        unsigned exit_bit = state.rev_side < 0 ? REV_EXIT_LEFT : REV_EXIT_RIGHT;
        uint32_t elapsed = now - state.rev_started;

        /* 定时起转时可能仍压着退出探头，必须先灭过再亮才算转正。 */
        if (!(m & exit_bit)) state.rev_exit_armed = 1;
        if (elapsed < REV_MAX_MS
            && (elapsed < REV_MIN_EXIT_MS || !state.rev_exit_armed
                || !(m & exit_bit) || count > 3)) {
            pivot(state.rev_side, REV_PWM);
            return 1;
        }
        int side = state.rev_side;
        state.rev_side = 0;
        state.rearm_run = 0;
        state.rev_cool_until = now + REV_COOL_MS;
        state.recovering = 1;
        state.recovery_pos = 0;
        reset_boost();
        /* 只有正常回线才反打。超时退出和十字接管都不启动反打。 */
        if (COUNTER_MS && elapsed < REV_MAX_MS) {
            state.counter_side = -side;
            state.counter_until = now + COUNTER_MS;
            pivot(state.counter_side, COUNTER_PWM);
            return 1;
        }
        return 0;
    }

    if (state.cross_lock || state.need_clear) {
        state.pending_side = 0;
        state.lost_side = 0;
        state.rearm_run = 0;
        return 0;
    }
    /* 出弯扫到外沿时仍是同一条线。仅靠冷却到期不能判定已经回正。 */
    if (state.recovering) {
        int cooled = (int32_t)(state.rev_cool_until - now) <= 0;
        /* 岛内顶点可能只有外沿单亮，保留原来的定时放行。 */
        if ((cooled && state.island_side && m)
            || (solid_corner(m) && (cooled || state.rearm_run >= CLOSE_CORNER_FRAMES))) {
            state.recovering = 0;
        }
        else if (m == CENTER) {
            state.recovery_pos = 0;
            if (++state.rearm_run >= REV_REARM_FRAMES) state.recovering = 0;
            return 0;
        }
        else {
            state.rearm_run = 0;
            state.pd_valid = 0;
            reset_boost();
            if (m) {
                state.recovery_pos = sum / count;
            }
            else {
                /* 仅 X4/X5 后全灭可能是断路，不凭这点偏移原地找线。 */
                if (state.recovery_pos >= -10 && state.recovery_pos <= 10) return 0;
                if (!state.lost_side) {
                    state.lost_side = state.recovery_pos > 0 ? 1 : -1;
                    state.lost_since = now;
                }
                if (now - state.lost_since >= RECOVER_GAP_MS) state.recovering = 0;
            }
            if (state.recovering) {
                int turn = RECOVER_GAIN * state.recovery_pos;
                motor_set(RECOVER_PWM + turn, RECOVER_PWM - turn + RIGHT_TRIM_STRAIGHT);
                return 1;
            }
        }
    }

    if (!m) {
        if (!state.lost_side) {
            /* 高速时可能跳过 X1/X8。只记紧邻丢线前的单侧偏移，居中断路直走。 */
            state.lost_side = state.pending_side ? state.pending_side : last_side;
            state.pending_side = 0;
            state.lost_since = now;
        }
        if (!state.lost_side) return 0;
        if (now - state.lost_since < LOST_REV_MS) {
            state.pd_valid = 0;
            motor_set(DRAFT_PWM, DRAFT_PWM);
            return 1;
        }
        state.pending_side = state.lost_side;
        state.edge_probe = 0;
        state.lost_side = 0;
    }
    else if (!(m & ~0x06U) && state.island_side <= 0) state.line_side = -1;
    else if (!(m & ~0x60U) && state.island_side >= 0) state.line_side = 1;

    if (m != CENTER) state.centered_run = 0;
    if ((m & OUTER) == OUTER) {
        state.pending_side = 0;
    }
    else if (m & OUTER) {
        int side = (m & 0x01U) ? -1 : 1;
        if (state.pending_side != side) {
            state.pending_side = side;
            state.edge_probe = !state.island_side && !(m & CENTER);
            state.pending_since = now;  /* 同一侧持续亮不能反复刷新等待时间 */
        }
    }
    else if (state.pending_side && m == CENTER
             && (state.edge_probe || ++state.centered_run >= CORNER_CLEAR_FRAMES)) {
        /* 允许过角时短暂扫过中线，但回正后不能在下一处断路触发旧转向。 */
        state.pending_side = 0;
    }

    if (!state.pending_side) return 0;
    state.pd_valid = 0;
    if ((state.edge_probe && now - state.pending_since < EDGE_PROBE_MS)
        || ((m & CENTER) && now - state.pending_since < REV_DELAY_MS)) {
        motor_set(DRAFT_PWM, DRAFT_PWM);
        return 1;
    }

    state.rev_side = state.pending_side;
    state.pending_side = 0;
    state.rev_started = now;
    state.rev_exit_armed = !(m & (state.rev_side < 0 ? REV_EXIT_LEFT : REV_EXIT_RIGHT));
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
        /* I2C 失败也会读到 0，不能当成中线消失。 */
        state.pd_valid = 0;
        state.cross_confirm = 0;
        state.arc_center_since = 0;
        if (state.counter_side) {
            state.counter_side = 0;
            motor_stop();  /* 读失败不能把 10ms 反打延长到通信超时 */
        }
        state.cross_clear = 0;
        state.narrow_run = 0;
        state.rearm_run = 0;
        state.recovery_pos = 0;
        state.lost_side = state.line_side = 0;
        state.clear_since = 0;
        reset_boost();
        if (!state.i2c_failed) {
            state.i2c_failed = 1;
            state.i2c_failed_at = now;
        }
        if (now - state.i2c_failed_at >= I2C_FAIL_MS) follow_stop();
        else if (state.junction_side) drive_junction(now); /* 定时转向仍按时结束 */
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

    /* 两端各至少一颗压线，排除仅 X1~X6 或 X3~X8 亮的单侧宽弯。 */
    cross = (m & 0x03U) && (m & 0xC0U)
         && (count >= 6 || (m & 0x42U) == 0x42U);
    if (!state.island_side) {
        update_cross(now, m, cross, count);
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

    if (cross && (!state.rev_side || (!state.island_side && count >= CROSS_MIN_BLACK))) {
        /* 七路强信号首帧就暂停误转。仅一帧时保留原转向，下一帧可恢复。 */
        if (state.cross_lock) state.arc_phase = ARC_OFF;
        state.arc_center_since = 0;
        state.counter_side = 0;
        state.pending_side = 0;
        state.rearm_run = 0;
        state.recovery_pos = 0;
        state.lost_side = state.line_side = 0;
        state.pd_valid = 0;
        motor_set(CROSS_PWM, CROSS_PWM);
        return;
    }

    if (state.counter_side) {
        if ((int32_t)(state.counter_until - now) > 0) {
            pivot(state.counter_side, COUNTER_PWM);
            return;
        }
        state.counter_side = 0;
    }

    if (drive_first_arc(now, m, count, sum)) return;

    if (ISLAND_ENABLE && state.islands_completed < FINISH_ISLANDS && !state.rev_side) {
        int side = branch_side(m);
        int ready = state.island_side
                  ? now - state.island_since >= ISLAND_MIN_MS
                  : !state.cross_lock && !state.need_clear
                    && state.cross_total >= ISLAND_START_CROSSES
                    && (int32_t)(state.exit_cool_until - now) <= 0
                    && (int32_t)(state.rev_cool_until - now) <= 0;
        if (side && ready) {
            /* 入口朝支线转，出口反向转回主线。 */
            start_junction(now, !state.island_side, state.island_side ? -side : side);
            drive_junction(now);
            return;
        }
    }

    /* 六边形各顶点沿入岛方向转。下岛已用原始读数判完，反侧外沿扫到
     * 主线时不反向起转，也不让它拉偏位置重心。X2~X7 仍正常纠偏。 */
    if (state.island_side && !state.rev_side) {
        unsigned opposite = state.island_side > 0 ? 0x01U : 0x80U;
        if ((m & OUTER) == opposite) {
            state.pending_side = 0;
            state.lost_side = state.line_side = 0; /* 屏蔽外沿造成的零掩码不算全灭 */
            m &= ~opposite;
            sum -= opposite == 0x01U ? -70 : 70;
            --count;
        }
    }
    if (drive_corner(now, m, count, sum)) return;

    if (count == 0) {
        state.pd_valid = 0;
        motor_set(STRAIGHT_PWM, STRAIGHT_PWM + RIGHT_TRIM_STRAIGHT);
        return;
    }

    /* X3~X6 内按重心渐进纠偏，避免刚压到 X3 或 X6 就切到大差速。 */
    int near_center = (m & ~NEAR_CENTER) == 0U;
    {
        int centered = near_center || (m & CENTER) == CENTER;
        int inner_off = (m & CENTER) && !centered;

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

    /* 小偏差保持居中时的外轮速度和右轮补偿，只逐步减慢内轮。
     * 换侧时从第一档重新开始，回中立即清零，不叠加量化位置的微分。 */
    if (near_center) {
        int pos = sum / count;
        if (!state.pd_valid) state.center_correction = 0;
        int correction = near_correction(pos);
        state.left = CENTER_PWM + (correction < 0 ? correction : 0);
        state.right = CENTER_PWM - (correction > 0 ? correction : 0);
        state.pd_valid = 1;
        state.previous_error = pos;
        state.derivative = 0;
    }
    /* 累加量直接加到轮速上，且左右反置：
     *   左侧传感器（X1~X4）→ 加给右轮
     *   右侧传感器（X5~X8）→ 加给左轮
     */
    else {
        state.center_correction = 0;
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

    }

    {
        /* 小偏差时保留机械补偿，防止单亮时右轮突然少 30。 */
        if (near_center || (m & CENTER) == CENTER) {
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
        if (!near_center) {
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
