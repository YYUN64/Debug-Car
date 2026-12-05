/**
  ******************************************************************************
  * @file    follow.c
  * @brief   循迹控制：小偏差 PD + 大偏差强弧 + 丢线找线
  *
  * 结构（2026-12-05 重构，方案来自 Codex 复核）：
  *   1) 居中/小偏差：PD（KP=2, KD=2，含微分滤波）
  *   2) 偏到外侧：按 blend 比例过渡到"内轮降、外轮升"的强弧（680/140）
  *   3) 丢线：先延续最近弯向 100ms，再左右扫线；重见线立即恢复闭环
  *   4) 十字：两端黑且 5~7 路 → 直行并计数，第 5 次停车
  *   5) 八路全黑：直行（不计十字）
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

enum {
    PERIOD_MS = 5,
    PWM_MAX = 860,
    STRAIGHT_PWM = 260,      /* 350 → 260：直角识别不过来，先降速换时间 */
    CROSS_PWM = 260,
    LEFT_TRIM_PCT = 4,       /* 实测左轮慢约 4%：两轮都正转时给左轮补上，否则直道会一直往左偏 */

    CENTER_DEADBAND = 5,       /* 位置单位，相邻探头间距为 20 */
    FORWARD_MIN_PWM = 170,     /* 内轮抬高：同样速度下轮差更小，转得温和 */
    PD_LIMIT = 140,
    KD = 2,
    D_LIMIT = 35,

    ARC_BEGIN = 30,
    ARC_FULL = 60,
    ARC_SLOW_PCT = 85,       /* 强弧时整体降速到基速的 85%，外轮不再加速 */
    ARC_INNER_PWM = 110,     /* 强弧内轮（比 FORWARD_MIN_PWM 更低，转弯靠它） */
    SLEW_NORMAL = 35,          /* 每 5ms 每轮允许变化的 PWM */
    SLEW_TURN = 85,

    LOST_ARC_MS = 100,
    SCAN_HALF_MS = 300,
    SCAN_LEGS = 4,
    SCAN_PWM = 340,            /* 扫线时一轮正转、一轮反转 */
    REACQUIRE_MAX_BLACK = 4,
    REACQUIRE_FRAMES = 2,
    I2C_FAIL_MS = 100,

    TURN_MIN_MS = 150,         /* 至少转这么久，避免刚触发就被中线打断 */
    TURN_HOLD_MS = 600,       /* X1/X8 单独：原地急转保持多久 */
    TURN_PAIR_HOLD_MS = 700,  /* X1X2 / X7X8：保持多久（可单独设） */
    TURN_PAIR_PWM = 180,       /* X1X2/X7X8 稳态反向 PWM（90 太小，转不动） */
    TURN_KICK_PWM = 500,       /* 起转脉冲：先给大占空比把轮子带动起来 */
    TURN_KICK_MS = 50,

    CROSS_ENTER_FRAMES = 3,
    CROSS_CLEAR_FRAMES = 10,
    CROSS_STOP_COUNT = 5
};

static struct {
    int running, finished;
    int left, right;
    unsigned mask;
    int last_dir;
    int previous_error, derivative, pd_valid;

    int searching, search_dir, reacquire;
    uint32_t lost_at;
    int i2c_failed;
    uint32_t i2c_failed_at;

    int cross_run, cross_latched, cross_clear, crosses;

    /* 特殊转弯保持 */
    uint32_t turn_started_at, turn_hold_ms, turn_kick_at;
    unsigned turn_mask;
    int turn_outer, turn_inner, turn_dir, turn_kick_pending;
    int latch_active;
    uint32_t turn_cool;      /* 转弯结束后冷却，期间不再触发特殊转弯 */
    uint32_t started_at, last_tick, lap_ms;
} state;

static int clamp(int value, int lo, int hi)
{
    if (value < lo) return lo;
    if (value > hi) return hi;
    return value;
}

static int magnitude(int value)
{
    return value < 0 ? -value : value;
}

static void beep(uint32_t duration)
{
    GPIOC->BRR = 1U << 13;
    delay_ms(duration);
    GPIOC->BSRR = 1U << 13;
}

static void drive(int left, int right, int step)
{
    /* 左轮慢 4%：两轮都正转时才补，并且只补不改下限（原来只把左轮抬到 170，
     * 造成左右不对称：往右拐时左轮被强行加速，出弯也走不直） */
    if (left > 0 && right > 0) {
        left += left * LEFT_TRIM_PCT / 100;
    }
    left = clamp(left, -PWM_MAX, PWM_MAX);
    right = clamp(right, -PWM_MAX, PWM_MAX);
    state.left += clamp(left - state.left, -step, step);
    state.right += clamp(right - state.right, -step, step);
    motor_set(state.left, state.right);
}

/* 保持期间按锁存动作输出；低占空比反转前先给一个起转脉冲 */
static void drive_held_turn(uint32_t now)
{
    int inner = state.turn_inner;

    if (state.turn_kick_pending) {
        inner = -TURN_KICK_PWM;
    }
    else if ((state.turn_mask == 0x03U || state.turn_mask == 0xC0U) &&
             now - state.turn_kick_at < TURN_KICK_MS) {
        inner = -TURN_KICK_PWM;
    }

    if (state.turn_dir > 0) {
        drive(state.turn_outer, inner, SLEW_TURN);
    }
    else {
        drive(inner, state.turn_outer, SLEW_TURN);
    }

    if (state.turn_kick_pending &&
        (state.turn_dir > 0 ? state.right : state.left) == -TURN_KICK_PWM) {
        state.turn_kick_pending = 0;
        state.turn_kick_at = now;
    }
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
    state.turn_hold_ms = 0;
    state.turn_mask = 0;
    state.turn_kick_pending = 0;
    state.pd_valid = 0;
    state.left = 0;
    state.right = 0;
    motor_stop();
}

int follow_running(void) { return state.running; }
int follow_finished(void) { return state.finished; }
int follow_lap_ms(void) { return (int)state.lap_ms; }
int follow_left_pwm(void)  { return state.left; }
int follow_mask(void)      { return (int)state.mask; }
int follow_right_pwm(void) { return state.right; }

static void search_line(uint32_t now)
{
    uint32_t age = now - state.lost_at;
    uint32_t elapsed;
    uint32_t leg;
    int dir = state.search_dir;

    if (state.last_dir != 0 && age < LOST_ARC_MS) {
        {
            int outer = STRAIGHT_PWM * ARC_SLOW_PCT / 100;

            if (dir > 0) drive(outer, ARC_INNER_PWM, SLEW_TURN);
            else         drive(ARC_INNER_PWM, outer, SLEW_TURN);
        }
        return;
    }

    elapsed = age - (state.last_dir != 0 ? LOST_ARC_MS : 0U);
    leg = (elapsed + SCAN_HALF_MS) / (2U * SCAN_HALF_MS);
    if (leg >= SCAN_LEGS) {
        follow_stop();
        return;
    }

    /* 先向记忆方向扫半程，再交替扫整程。 */
    if (leg & 1U) dir = -dir;
    drive(dir * SCAN_PWM, -dir * SCAN_PWM, SLEW_TURN);
}

void follow_tick(int ms)
{
    uint32_t now;
    uint32_t elapsed;
    unsigned m;
    int count = 0, sum = 0;
    int cross, pos, error, delta = 0, steer, blend, dir;
    int left, right, arc_left, arc_right;
    int extreme = 0;         /* 只有 X1 或只有 X8：外轮给 2 倍基速 */
    int i;

    (void)ms;  /* OLED 回调传 0，统一用实际时间调度。 */
    if (!state.running || state.finished) return;

    now = millis();
    elapsed = now - state.last_tick;
    if (elapsed < PERIOD_MS) return;
    state.last_tick = now;

    m = (unsigned)track_mask() & 0xFFU;
    state.mask = m;
    if (!track_ok()) {
        if (state.turn_hold_ms != 0U) {
            state.turn_hold_ms = 0;
            state.turn_kick_pending = 0;
            drive(0, 0, PWM_MAX);
        }
        state.pd_valid = 0;
        state.reacquire = 0;
        state.cross_run = 0;
        state.cross_clear = 0;
        if (!state.i2c_failed) {
            state.i2c_failed = 1;
            state.i2c_failed_at = now;
        }
        if (now - state.i2c_failed_at >= I2C_FAIL_MS) follow_stop();
        return;  /* 短暂通信失败保持上一条电机指令。 */
    }
    state.i2c_failed = 0;

    /* 动态转弯：保持期间一直看灰度，中线回来了就立刻结束，不等固定时间 */
    if (state.turn_hold_ms != 0U) {
        (void)track_mask();          /* 本拍读一次，锁存由 track.c 负责 */
        uint32_t held = now - state.turn_started_at;

        /* 任何一路非最外侧的探头看到线 → 已经转出来了 */
        if (held >= TURN_MIN_MS &&
            ((track_latch() & 0x18U) != 0U ||
             (track_latch() & 0x7EU) != 0U)) {
            state.turn_hold_ms = 0;          /* 转出来了 */
            state.turn_cool = now + 250U;
            track_latch_clear();
            state.turn_kick_pending = 0;
            state.pd_valid = 0;
            state.turn_mask = 0;
        }
        else if (held < state.turn_hold_ms) {
            drive_held_turn(now);
            return;
        }
        else {
            state.turn_hold_ms = 0;          /* 超时兜底：一直没看到线 */
            state.turn_kick_pending = 0;
            state.pd_valid = 0;
            state.turn_mask = 0;
        }
    }
    if (m != state.turn_mask) {
        state.turn_mask = 0;
    }

    for (i = 0; i < 8; ++i) {
        if (m & (1U << i)) {
            ++count;
            sum += 20 * i - 70;
        }
    }

    if (count == 0 || state.searching) {
        state.pd_valid = 0;
        state.cross_run = 0;
        state.cross_clear = 0;
        if (!state.searching) {
            state.searching = 1;
            state.lost_at = now;
            state.search_dir = state.last_dir < 0 ? -1 : 1;
        }

        if (count > 0 && count <= REACQUIRE_MAX_BLACK)
            ++state.reacquire;
        else
            state.reacquire = 0;

        if (state.reacquire < REACQUIRE_FRAMES) {
            search_line(now);
            return;
        }
        state.searching = 0;
        state.reacquire = 0;
    }

    cross = count >= 5 && count < 8 && (m & 0x81U) == 0x81U;
    if (cross && !state.cross_latched) {
        if (++state.cross_run >= CROSS_ENTER_FRAMES) {
            state.cross_latched = 1;
            if (++state.crosses >= CROSS_STOP_COUNT) {
                state.finished = 1;
                state.lap_ms = now - state.started_at;
                follow_stop();
                beep(300);
                return;
            }
        }
    } else {
        state.cross_run = 0;
    }

    if (state.cross_latched && count <= 2) {
        if (++state.cross_clear >= CROSS_CLEAR_FRAMES) {
            state.cross_latched = 0;
            state.cross_clear = 0;
        }
    } else {
        state.cross_clear = 0;
    }

    if (cross || count == 8) {
        state.pd_valid = 0;
        i = cross ? CROSS_PWM : STRAIGHT_PWM;
        drive(i, i, SLEW_NORMAL);
        return;
    }

    pos = sum / count;
    dir = pos < 0 ? -1 : 1;
    blend = clamp((magnitude(pos) - ARC_BEGIN) * 100 /
                  (ARC_FULL - ARC_BEGIN), 0, 100);

    /* 单侧宽图案的质心可能靠内，外沿提供急弯前馈。 */
    if ((m & 0x80U) && !(m & 0x07U)) {
        dir = 1;
        blend = 100;
        extreme = ((m & 0x7FU) == 0U);      /* 只有 X8 单独亮 */
    } else if ((m & 0x01U) && !(m & 0xE0U)) {
        dir = -1;
        blend = 100;
        extreme = ((m & 0xFEU) == 0U);      /* 只有 X1 单独亮 */
    }

    /* --- 特殊转弯（精确图案，触发后保持一段时间） ---
     * X1/X8 单独：外 220 / 内 -220 原地急转
     * X1X2/X7X8 ：外 220 / 内 -180（先 -500 起转 50ms）
     * X2X3/X6X7 ：外 260 / 内 110 边走边拐
     */
    if ((int32_t)(now - state.turn_cool) >= 0 && m != state.turn_mask &&
        (m == 0x01U || m == 0x80U || m == 0x03U || m == 0xC0U ||
         m == 0x06U || m == 0x60U)) {
        int pair = (m == 0x03U || m == 0xC0U);
        int forward_arc = (m == 0x06U || m == 0x60U);

        state.turn_mask = m;
        state.turn_dir = (m & 0x0FU) ? -1 : 1;
        state.turn_outer = forward_arc ? STRAIGHT_PWM : 360;   /* 外轮 360：加速 */
        state.turn_inner = forward_arc ? 110 : 0;              /* 内轮 0：停住 */
        state.turn_started_at = now;
        state.latch_active = 1;
        track_latch_clear();
        state.turn_hold_ms = pair ? TURN_PAIR_HOLD_MS : TURN_HOLD_MS;
        state.turn_kick_pending = 0;                           /* 不再反转，无需起转 */
        (void)pair;
        state.last_dir = state.turn_dir;
        state.pd_valid = 0;
        state.cross_run = 0;
        state.cross_clear = 0;
        drive_held_turn(now);
        return;
    }

    if (magnitude(pos) > CENTER_DEADBAND || blend > 0)
        state.last_dir = dir;

    error = dir * clamp(magnitude(pos) - CENTER_DEADBAND, 0, 70);
    if (state.pd_valid && elapsed <= 20U) {
        delta = (error - state.previous_error) * PERIOD_MS / (int)elapsed;
        state.derivative = (3 * state.derivative + delta) / 4;
    } else {
        state.derivative = 0;
    }
    if (blend > 0) {
        state.derivative = 0;      /* 强弧阶段不用 D，出弯不残留过冲 */
    }

    state.previous_error = error;
    state.pd_valid = 1;

    /* 分段 P：中间更灵（斜率 4），过渡区 1，外半段 0.5（两侧不再过猛）
     * 分界点 |error| = 10、25（死区 5 时对应 |pos| = 15、30），切段连续 */
    {
        int abs_error = magnitude(error);
        /* 斜率 5 / 1.5 / 0.5（×2 后用整数算，保留 0.5 精度）：
         * 小偏差更灵（X4/X5：20 → 25），大偏差不加，靠强弧兜底 */
        int p = (10 * clamp(abs_error, 0, 10)
              +  3 * clamp(abs_error - 10, 0, 15)
              +      clamp(abs_error - 25, 0, 70)) / 2;

        if (error < 0) {
            p = -p;
        }

        steer = clamp(p + clamp(KD * state.derivative, -D_LIMIT, D_LIMIT),
                      -PD_LIMIT, PD_LIMIT);

        /* 只有 X2 或 X7 单独亮：转向力度加强 50% */
        if (m == 0x02U || m == 0x40U) {
            steer = steer * 15 / 10;
            steer = clamp(steer, -PD_LIMIT, PD_LIMIT);
        }
    }
    left = STRAIGHT_PWM + steer;
    right = STRAIGHT_PWM - steer;
    {
        int outer;
        int inner;

        (void)extreme;
        outer = STRAIGHT_PWM * ARC_SLOW_PCT / 100;   /* 普通弯：只降速 */
        inner = ARC_INNER_PWM;

        arc_left  = (dir > 0) ? outer : inner;
        arc_right = (dir > 0) ? inner : outer;
    }
    left += (arc_left - left) * blend / 100;
    right += (arc_right - right) * blend / 100;
    drive(left, right, blend > 0 ? SLEW_TURN : SLEW_NORMAL);
}
