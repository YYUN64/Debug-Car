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
    REV_HOLD_MS = 1500,      /* 反转的安全上限（正常情况下由“图案变化”提前退出） */
    REV_DELAY_MS = 70,      /* 最外侧亮起后延迟多久才反转 */
    X36_HOLD_MS = 100,       /* X3+X6 同时亮：速度保持 100ms */
    PWM_MAX = 860,
    STRAIGHT_PWM = 220,      /* 基速 110（车主定）；转弯靠往上加 */
    CROSS_PWM = 260,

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


    JUNCTION_MS = 280,       /* 上/下岛拐弯持续多久 */
    SEQ_WINDOW_MS = 250,     /* 三次依次亮必须在这么短时间内走完 */
    SEQ_COOL_MS = 1500,      /* 触发后多久不认新序列 */
    JUNCTION_LEFT = 380,     /* 右拐：左轮正转 */
    JUNCTION_RIGHT = -120,   /* 右拐：右轮小反转 */

    CROSS_ENTER_FRAMES = 3,
    CROSS_CLEAR_FRAMES = 10,
    CROSS_STOP_COUNT = 5
};

static struct {
    int running, finished;
    int left, right;
    unsigned mask;
    int last_dir;
    int curve_mode;      /* 1 = 弯道模式（多边形/缓弯） */
    int curve_in_cnt, curve_out_cnt;
    uint32_t rev_until;      /* 反转保持到什么时候 */
    uint32_t ext_since;      /* 最外侧开始亮的时刻 */
    uint32_t x36_until;      /* X3+X6 期间的速度保持到什么时候 */
    int rev_pending;         /* 已提交反转请求，等待执行 */
    int rev_discard;         /* 等待期间读到 X3==X6，到点后丢弃 */
    uint32_t rev_at;         /* 请求提交时刻 */
    int rev_left, rev_right; /* 提交时锁定的目标速度 */
    int x36_left, x36_right;
    int ext_side;            /* +1 = X8，-1 = X1，0 = 无 */
    int rev_side;            /* +1 = 右轮反转，-1 = 左轮反转 */
    int steer_mag;      /* 转向量：只增不减（除非完全丢线才回落） */
    int previous_error, derivative, pd_valid;

    int searching, search_dir, reacquire;
    uint32_t lost_at;
    int i2c_failed;
    uint32_t i2c_failed_at;

    int cross_run, cross_latched, cross_clear, crosses;
    int up_state, down_state;     /* X8→X7→X6 / X1→X2→X3 走到第几步 */
    uint32_t up_t, down_t;        /* 上一步的时刻 */
    uint32_t seq_cool_until;      /* 序列冷却到什么时候 */
    uint32_t junction_until;      /* 上/下岛拐弯保持到什么时候 */
    int junction_dir;             /* +1 = 右拐上岛，-1 = 左拐下岛 */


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

    int i;

    (void)ms;  /* OLED 回调传 0，统一用实际时间调度。 */
    if (!state.running || state.finished) return;

    now = millis();
    elapsed = now - state.last_tick;
    if (elapsed < PERIOD_MS) return;
    state.last_tick = now;

    /* 反转保持中：X1 触发的转到 X5 亮为止；X8 触发的转到 X4 亮为止 */
    if ((int32_t)(state.rev_until - now) > 0) {
        unsigned rm = (unsigned)track_mask() & 0xFFU;
        int done = (state.rev_side > 0) ? (rm & 0x10U)   /* X5 */
                                        : (rm & 0x08U);  /* X4 */

        if (done == 0U) {
            drive(state.rev_left, state.rev_right, SLEW_NORMAL);
            return;
        }

        state.rev_until = 0;      /* 对侧探头看到线 → 退出反转 */
    }

    m = (unsigned)track_mask() & 0xFFU;
    state.mask = m;

    /* 草稿等待期：每拍都看灰度
     *   · 期间读到 X3==X6  → 舍去草稿
     *   · 满 200ms        → 执行草稿
     *   · 其它             → 速度锁 220/220 等 */
    if (state.rev_pending) {
        if ((m & 0x24U) == 0x24U) {
            state.rev_discard = 1;          /* 只做标记，仍然等满 200ms */
        }

        if ((now - state.rev_at) >= REV_DELAY_MS) {
            state.rev_pending = 0;

            if (state.rev_discard) {
                state.rev_discard = 0;      /* 到点：丢弃，不执行 */
            }
            else {
                state.rev_until = now + 0x7FFFFFFFU;  /* 不设超时，靠图案变化退出 */
            }
        }
        else {
            drive(290, 290, SLEW_NORMAL);   /* 等待中：锁 220/220 */
            return;
        }
    }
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

    /* ---------- 十字：X1~X8 全亮 ----------
     * 车正压在横线上时整条探头都被遮住，所以 8 路全黑就是十字。
     * 连续 3 帧才算（防止一瞬间的毛刺）；计一次数就锁存，
     * 等回到窄线（<=2 路）再解锁，同一个路口不会重复计数。
     */
    if (count == 8) {
        state.up_state = 0;      /* 压到十字上时，顺序判据一律作废 */
        state.down_state = 0;
        if (!state.cross_latched) {
            if (++state.cross_run >= CROSS_ENTER_FRAMES) {
                state.cross_run = 0;
                state.cross_latched = 1;
                if (++state.crosses >= CROSS_STOP_COUNT) {
                    state.finished = 1;
                    state.lap_ms = now - state.started_at;
                    follow_stop();
                    beep(300);
                    return;
                }
            }
        }
        state.pd_valid = 0;
        drive(STRAIGHT_PWM, STRAIGHT_PWM, SLEW_NORMAL);
        return;
    }

    /* 离开十字：窄线才解锁 */
    if (state.cross_latched && count <= 2) {
        if (++state.cross_clear >= CROSS_CLEAR_FRAMES) {
            state.cross_latched = 0;
            state.cross_clear = 0;
        }
    }
    else {
        state.cross_clear = 0;
    }

    /* ---------- 岔口：按探头亮起的顺序分上岛 / 下岛 ----------
     * 上岛：X8→X7→X6 依次亮（六边形的斜边从右侧扫进探头排）
     * 下岛：X1→X2→X3 依次亮（绕完一圈回主线时从左侧扫进来）
     * 三次必须在 250ms 内走完；触发后 1.5s 不认新序列，
     * 否则拐弯本身把线扫过探头排，会立刻被当成"下岛"。
     */
    if ((int32_t)(state.seq_cool_until - now) > 0) {
        state.up_state = 0;
        state.down_state = 0;
    }
    else {
        if (state.up_state == 0 && (m & 0x80U)) {
            state.up_state = 1;
            state.up_t = now;
        }
        if (state.up_state == 1 && (m & 0x40U)) {
            state.up_state = 2;
            state.up_t = now;
        }
        if (state.up_state == 2 && (m & 0x20U)) {
            state.up_state = 0;
            state.down_state = 0;
            state.seq_cool_until = now + SEQ_COOL_MS;
            state.junction_until = now + JUNCTION_MS;
            state.junction_dir = 1;              /* 右拐上岛 */
        }
        if (state.up_state != 0 && (now - state.up_t) > SEQ_WINDOW_MS) {
            state.up_state = 0;
        }

        if (state.down_state == 0 && (m & 0x01U)) {
            state.down_state = 1;
            state.down_t = now;
        }
        if (state.down_state == 1 && (m & 0x02U)) {
            state.down_state = 2;
            state.down_t = now;
        }
        if (state.down_state == 2 && (m & 0x04U)) {
            state.down_state = 0;
            state.up_state = 0;
            state.seq_cool_until = now + SEQ_COOL_MS;
            state.junction_until = now + JUNCTION_MS;
            state.junction_dir = -1;             /* 左拐下岛 */
        }
        if (state.down_state != 0 && (now - state.down_t) > SEQ_WINDOW_MS) {
            state.down_state = 0;
        }
    }

    if ((int32_t)(state.junction_until - now) > 0) {
        if (state.junction_dir > 0) {
            drive(JUNCTION_LEFT, JUNCTION_RIGHT, SLEW_TURN);    /* 右拐 */
        }
        else {
            drive(JUNCTION_RIGHT, JUNCTION_LEFT, SLEW_TURN);    /* 左拐 */
        }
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
        static const int k_inc[8]     = { 0, 120, 60, 90, 90, 60, 120, 0 };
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

        /* 反置：左边传感器亮 → 加右轮、减左轮；右边亮 → 加左轮、减右轮 */
        {
            int base = state.curve_mode ? (STRAIGHT_PWM * 80 / 100) : STRAIGHT_PWM;

            state.left = base + rsum - ldec;
            state.right = base + lsum - rdec;
        }

        if (state.left < 0)  state.left = 0;
        if (state.right < 0) state.right = 0;

        if (state.left > PWM_MAX) state.left = PWM_MAX;
        if (state.right > PWM_MAX) state.right = PWM_MAX;

        /* 补丁：最外侧亮起后【延迟 200ms】才反转（避免误判瞬间就急转） */
        if (m & 0x01U) {
            if (state.ext_side != -1) {
                state.ext_side = -1;
                state.ext_since = now;
            }
        }
        else if (m & 0x80U) {
            if (state.ext_side != 1) {
                state.ext_side = 1;
                state.ext_since = now;
            }
        }
        else {
            state.ext_side = 0;
            /* 草稿不因 X1/X8 消失而作废（车主：写进去就是写进去了） */
        }

        /* 检测到 X1/X8：写入草稿（后续 X1/X8 变不变都不影响） */
        if (state.ext_side != 0 && state.rev_pending == 0) {
            state.rev_pending = 1;
            state.rev_discard = 0;
            state.rev_at = now;

            if (state.ext_side == -1) {          /* X1 → 左轮反转，原地左转 */
                state.rev_left = -300;
                state.rev_right = 300;
                state.rev_side = 1;
            }
            else {                               /* X8 → 右轮反转，原地右转 */
                state.rev_left = 300;
                state.rev_right = -300;
                state.rev_side = -1;
            }
        }
    }

    drive(state.left, state.right, SLEW_NORMAL);
}
