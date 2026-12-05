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
    HOLD_MS = 300,           /* 输出保持：每 300ms 才更新一次转向动作 */
    PWM_MAX = 860,
    STRAIGHT_PWM = 110,      /* 基速 110（车主定）；转弯靠往上加 */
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


    CROSS_ENTER_FRAMES = 3,
    CROSS_CLEAR_FRAMES = 10,
    CROSS_STOP_COUNT = 5
};

static struct {
    int running, finished;
    int left, right;
    unsigned mask;
    int last_dir;
    uint32_t hold_until;
    int hold_left, hold_right;
    int steer_mag;      /* 转向量：只增不减（除非完全丢线才回落） */
    int previous_error, derivative, pd_valid;

    int searching, search_dir, reacquire;
    uint32_t lost_at;
    int i2c_failed;
    uint32_t i2c_failed_at;

    int cross_run, cross_latched, cross_clear, crosses;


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
    state.steer_mag = 0;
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
int follow_left_pwm(void)  { return state.left; }
int follow_mask(void)      { return (int)state.mask; }
int follow_right_pwm(void) { return state.right; }

void follow_tick(int ms)
{
    uint32_t now;
    uint32_t elapsed;
    unsigned m;
    int count = 0, sum = 0;
    int cross;

    int i;

    (void)ms;  /* OLED 回调传 0，统一用实际时间调度。 */
    if (!state.running || state.finished) return;

    now = millis();
    elapsed = now - state.last_tick;
    if (elapsed < PERIOD_MS) return;
    state.last_tick = now;

    /* 保持窗口内：继续执行上一次的动作，不重新计算 */
    if ((int32_t)(state.hold_until - now) > 0) {
        drive(state.hold_left, state.hold_right, SLEW_NORMAL);
        return;
    }

    m = (unsigned)track_mask() & 0xFFU;
    state.mask = m;
    if (!track_ok()) {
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


    for (i = 0; i < 8; ++i) {
        if (m & (1U << i)) {
            ++count;
            sum += 20 * i - 70;
        }
    }

    /* 看不到线：不做任何“找线”动作（不扫线、不反转），直接按上一次的方向
     * 用最小差速继续走，等着重新看到线。 */
    if (count == 0) {
        state.searching = 0;
        state.pd_valid = 0;
        state.reacquire = 0;
        state.cross_run = 0;
        state.cross_clear = 0;

        state.left = STRAIGHT_PWM;
        state.right = STRAIGHT_PWM;
        motor_set(state.left, state.right);
        return;
    }
    state.searching = 0;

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


    /* 只做加法：基准 110 + 每一路增量，谁的增量大就给谁那一侧加速
     *   左侧 X1 +80、X2 +30、X3 +50、X4 +20
     *   右侧 X8 +80、X7 +30、X6 +50、X5 +20
     * 另一侧保持基速不变（不做任何减法）。
     */
    {
        static const int k_inc[8] = { 110, 60, 80, 90, 90, 80, 60, 110 };
        int lsum = 0;            /* 必须从 0 开始，之前是 70 → 居中时总偏左 */
        int rsum = 0;
        int amount;
        int i2;

        for (i2 = 0; i2 < 4; i2++) {
            if (m & (1u << i2)) {
                lsum += k_inc[i2];
            }
        }
        for (i2 = 4; i2 < 8; i2++) {
            if (m & (1u << i2)) {
                rsum += k_inc[i2];
            }
        }

        amount = lsum + rsum;                /* 纯加法：基速已经是 110 */

        if (rsum > lsum) {
            state.left = STRAIGHT_PWM + amount;    /* 往右：左轮加速 */
            state.right = STRAIGHT_PWM;            /* 右轮保持 */
        }
        else if (lsum > rsum) {
            state.left = STRAIGHT_PWM;             /* 左轮保持 */
            state.right = STRAIGHT_PWM + amount;   /* 往左：右轮加速 */
        }
        else {
            state.left = STRAIGHT_PWM;             /* 两侧相等：直行 */
            state.right = STRAIGHT_PWM;
        }

        if (state.left > PWM_MAX) state.left = PWM_MAX;
        if (state.right > PWM_MAX) state.right = PWM_MAX;

        /* 补丁：最外侧压线 → 对侧轮直接反转 */
        if (m & 0x01U) {
            state.right = -220;      /* 看到 X1（最左）→ 右轮反转，原地左转 */
        }
        else if (m & 0x80U) {
            state.left = -220;       /* 看到 X8（最右）→ 左轮反转，原地右转 */
        }
    }

    state.hold_left = state.left;
    state.hold_right = state.right;
    state.hold_until = now + HOLD_MS;

    drive(state.left, state.right, SLEW_NORMAL);
}
