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
    REV_DELAY_MS = 200,      /* X1/X8 亮起后延迟多久才反转 */
    REV_DELAY_SOFT_MS = 30,  /* X2/X7 的等待时间（短，快速反应） */
    X36_HOLD_MS = 100,       /* X3+X6 同时亮：速度保持 100ms */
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

    /* X3+X6 保持窗口：速度不变，直接输出锁存值 */
    if ((int32_t)(state.x36_until - now) > 0) {
        drive(state.x36_left, state.x36_right, SLEW_NORMAL);
        return;
    }

    /* 反转保持中：X1→X5、X8→X4、X2→X4、X7→X5 亮就退出 */
    if ((int32_t)(state.rev_until - now) > 0) {
        unsigned rm = (unsigned)track_mask() & 0xFFU;
        unsigned watch;

        /* 正在执行 X2/X7 的反转时，若最外侧 X1/X8 亮起 → 升级为 ±300 分支 */
        if (state.rev_side == 2 || state.rev_side == -2) {
            if (rm & 0x01U) {
                state.rev_left = -300;
                state.rev_right = 300;
                state.rev_side = 1;
            }
            else if (rm & 0x80U) {
                state.rev_left = 300;
                state.rev_right = -300;
                state.rev_side = -1;
            }
        }

        switch (state.rev_side) {
        case  1: watch = (rm & 0x10U); break;   /* X1 触发 → X5 亮退出 */
        case -1: watch = (rm & 0x08U); break;   /* X8 触发 → X4 亮退出 */
        case  2: watch = (rm & 0x08U); break;   /* X2 触发 → X4 亮退出 */
        default: watch = (rm & 0x10U); break;   /* X7 触发 → X5 亮退出 */
        }

        int done = (int)watch;

        if ((rm & 0x18U) != 0U) {
            done = 1;                 /* 兜底：X4 或 X5 看到线也算转出来了 */
        }

        if (done == 0U) {
            drive(state.rev_left, state.rev_right, SLEW_NORMAL);
            return;
        }

        state.rev_until = 0;      /* 对侧探头看到线 → 退出反转 */
    }

    m = (unsigned)track_mask() & 0xFFU;
    state.mask = m;

    /* 草稿等待期（X1/X8 等 200ms，X2/X7 等 30ms），每拍都判断：
     *   ① X3==X6 成立        → 直接退出（草稿作废，不再反转）
     *   ② X1/X8 亮起          → 立刻升级为 ±300 并执行
     *   ③ 等待时间到          → 若期间见过 X3X6 则丢弃，否则执行
     *   ④ 其它                → 速度锁 220/220 继续等
     */
    if (state.rev_pending) {
        uint32_t wait = (state.rev_side == 2 || state.rev_side == -2)
                        ? REV_DELAY_SOFT_MS : REV_DELAY_MS;

        /* ① X3==X6：直接退出 */
        if ((m & 0x24U) == 0x24U) {
            state.rev_pending = 0;
            state.rev_discard = 0;
            state.rev_until = 0;
            state.left = STRAIGHT_PWM;
            state.right = STRAIGHT_PWM;
            motor_set(state.left, state.right);
            return;
        }

        /* ② X1/X8 亮起：升级为原地转并立即执行 */
        if (m & 0x01U) {
            state.rev_pending = 0;
            state.rev_left = -300;
            state.rev_right = 300;
            state.rev_side = 1;
            state.rev_until = now + 0x7FFFFFFFU;
            drive(state.rev_left, state.rev_right, SLEW_NORMAL);
            return;
        }
        if (m & 0x80U) {
            state.rev_pending = 0;
            state.rev_left = 300;
            state.rev_right = -300;
            state.rev_side = -1;
            state.rev_until = now + 0x7FFFFFFFU;
            drive(state.rev_left, state.rev_right, SLEW_NORMAL);
            return;
        }

        /* ③ 等待时间到 */
        if ((now - state.rev_at) >= wait) {
            state.rev_pending = 0;
            state.rev_until = now + 0x7FFFFFFFU;
        }
        else {
            /* ④ 继续等 */
            drive(220, 220, SLEW_NORMAL);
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


    /* 累加量直接加到轮速上，且左右反置：
     *   左侧传感器（X1~X4）→ 加给右轮
     *   右侧传感器（X5~X8）→ 加给左轮
     *   left = 110 + rsum，right = 110 + lsum
     */
    {
        static const int k_inc[8] = { 0, 0, 80, 120, 120, 80, 0, 0 };
        int lsum = 120;
        int rsum = 120;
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

        /* X3 与 X6 同时亮 → 锁住当前速度 0.3s（跨过 X1/X8 的转弯动作，
         * 避免被误判成十字） */
        if ((m & 0x24U) == 0x24U) {
            /* X3+X6 的同时如果最外侧也亮 → 直接原地转（300/-300） */
            if (m & 0x01U) {
                drive(-300, 300, SLEW_NORMAL);
                return;
            }
            if (m & 0x80U) {
                drive(300, -300, SLEW_NORMAL);
                return;
            }

            state.x36_left = (state.left == 0 && state.right == 0)
                             ? STRAIGHT_PWM : state.left;
            state.x36_right = (state.left == 0 && state.right == 0)
                              ? STRAIGHT_PWM : state.right;
            state.x36_until = now + X36_HOLD_MS;

            /* 跳过这次 X1/X8 的反转：清掉它的 200ms 计时 */
            state.ext_side = 0;
            state.rev_pending = 0;
            state.rev_until = 0;

            drive(state.x36_left, state.x36_right, SLEW_NORMAL);
            return;
        }
        else {
            /* 反置：左边传感器亮 → 加右轮（往左转）；右边亮 → 加左轮 */
            state.left = STRAIGHT_PWM + rsum;
            state.right = STRAIGHT_PWM + lsum;
        }

        if (state.left > PWM_MAX) state.left = PWM_MAX;
        if (state.right > PWM_MAX) state.right = PWM_MAX;

        /* 补丁：最外侧亮起后【延迟 200ms】才反转（避免误判瞬间就急转） */
        if ((m & 0x03U) == 0x03U) {          /* X1X2 同时亮 → 按 X1 处理 */
            if (state.ext_side != -1) {
                state.ext_side = -1;
                state.ext_since = now;
            }
        }
        else if ((m & 0xC0U) == 0xC0U) {     /* X7X8 同时亮 → 按 X8 处理 */
            if (state.ext_side != 1) {
                state.ext_side = 1;
                state.ext_since = now;
            }
        }
        else if (m & 0x01U) {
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
        else if (m & 0x02U) {          /* X2：弱一级的反转 */
            if (state.ext_side != -2) {
                state.ext_side = -2;
                state.ext_since = now;
            }
        }
        else if (m & 0x40U) {          /* X7：弱一级的反转 */
            if (state.ext_side != 2) {
                state.ext_side = 2;
                state.ext_since = now;
            }
        }
        else {
            state.ext_side = 0;
            /* 草稿不因 X1/X8 消失而作废（车主：写进去就是写进去了） */
        }

        /* 检测到 X1/X8/X2/X7：写入草稿；更高优先级的可以【覆盖】已有草稿
         * 优先级：X1/X8（原地转）> X2/X7（单轮转） */
        if (state.ext_side != 0) {
            int new_prio = (state.ext_side == -1 || state.ext_side == 1) ? 2 : 1;
            int cur_prio = (state.rev_side == 1 || state.rev_side == -1) ? 2 : 1;

            if (state.rev_pending == 0 || new_prio > cur_prio) {
            state.rev_pending = 1;
            state.rev_discard = 0;
            state.rev_at = now;              /* 覆盖时重新计时 */

            if (state.ext_side == -1) {          /* X1 → 左轮反转 -300 */
                state.rev_left = -300;
                state.rev_right = 300;
                state.rev_side = 1;
            }
            else if (state.ext_side == 1) {      /* X8 → 右轮反转 -300 */
                state.rev_left = 300;
                state.rev_right = -300;
                state.rev_side = -1;
            }
            else if (state.ext_side == -2) {     /* X2 → 左轮 0 / 右轮 220 */
                state.rev_left = 0;
                state.rev_right = 220;
                state.rev_side = 2;
            }
            else {                               /* X7 → 左轮 220 / 右轮 0 */
                state.rev_left = 220;
                state.rev_right = 0;
                state.rev_side = -2;
            }
            }
        }
    }

    drive(state.left, state.right, SLEW_NORMAL);
}
