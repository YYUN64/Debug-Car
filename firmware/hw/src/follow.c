/**
  ******************************************************************************
  * @file    follow.c
  * @brief   循迹控制：查表差速 + 滤波 D + 直角反转 + 顺序判据上/下岛
  *
  * 每次 tick 的优先级（上面的先执行，命中就 return）：
  *   1) 反转保持中 / 反转草稿等待（直角弯靠它过）
  *   2) 上岛（X8→X7→X6 新亮）/ 下岛（X1→X2→X3 新亮），迟 250ms 再拐
  *   3) 十字：8 路全黑，直行快速通过（CROSS_PWM）
  *   4) 查表差速：按哪几路压黑给左右轮加减，直道/弯道两套表
  *   5) 阻尼：位置微分滤波后压差速，抑制直线蛇形
  *
  * 灰度约定：track_mask() bit0 = X1 最左 … bit7 = X8 最右，1 = 压黑线
  * 位置：pos = 压黑各路 (20*i-70) 的平均值，约 ±70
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
    REV_DELAY_MS = 70,      /* 最外侧亮起后延迟多久才反转 */
    X36_HOLD_MS = 100,       /* X3+X6 同时亮：速度保持 100ms */
    PWM_MAX = 860,
    STRAIGHT_PWM = 250,      /* 直线基速（原 220，加 D 后小步提上来） */
    CROSS_PWM = 380,          /* 过十字/宽线：直线段，确认安全，可以快 */


    SLEW_NORMAL = 35,          /* 每 5ms 每轮允许变化的 PWM */
    SLEW_TURN = 85,

    I2C_FAIL_MS = 100,


    JUNCTION_MS = 300,       /* 上/下岛拐弯持续多久 */
    GATE_MS = 150,           /* 岛序列推进时，压住反转最多这么久 */
    REV_MIN_MS = 80,         /* 反转最少转这么久，防止一启动就被退出条件秒退 */
    ISLAND_DELAY_MS = 250,   /* 序列齐了再直行多久才开始拐（300ms 太极限） */
    SEQ_WINDOW_MS = 400,     /* 三步必须在这么短时间内走完（高速下一路约 50ms） */
    SEQ_COOL_MS = 1500,      /* 触发后多久不认新序列 */
    JUNCTION_LEFT = 380,     /* 右拐：左轮正转 */
    JUNCTION_RIGHT = -120,   /* 右拐：右轮小反转 */

    KD_DAMP = 2,             /* 阻尼系数：位置变化越快，越提前压一点 */

    /* 反转退出点：线扫到哪一路就停。
     * 原来左转等 X5(0x10)、右转等 X4(0x08)，都在中心另一侧，
     * 车身还有角速度，必然转过头；提前一路，到中线就停。
     * 还想更早：左转 0x04(X3)、右转 0x20(X6)。 */
    REV_EXIT_LEFT  = 0x08,   /* rev_side > 0：X1 触发、原地左转 */
    REV_EXIT_RIGHT = 0x10,   /* rev_side < 0：X8 触发、原地右转 */

    CROSS_ENTER_FRAMES = 3,
    CROSS_CLEAR_FRAMES = 10,
    CROSS_STOP_COUNT = 5
};

static struct {
    int running, finished;
    int left, right;
    unsigned mask;
    int curve_mode;      /* 1 = 弯道模式（多边形/缓弯） */
    int curve_in_cnt, curve_out_cnt;
    uint32_t rev_until;      /* 反转保持到什么时候 */
    uint32_t x36_until;      /* X3+X6 期间的速度保持到什么时候 */
    int rev_pending;         /* 已提交反转请求，等待执行 */
    int rev_discard;         /* 等待期间读到 X3==X6，到点后丢弃 */
    uint32_t rev_at;         /* 请求提交时刻 */
    int rev_left, rev_right; /* 提交时锁定的目标速度 */
    int x36_left, x36_right;
    int ext_side;            /* +1 = X8，-1 = X1，0 = 无 */
    int rev_side;            /* +1 = 右轮反转，-1 = 左轮反转 */
    int previous_error, derivative, pd_valid;

    int i2c_failed;
    uint32_t i2c_failed_at;

    int cross_run, cross_latched, cross_clear, crosses;
    unsigned prev_mask;           /* 上一拍的灰度，用来找"新亮"的探头 */
    unsigned fresh;               /* 本拍新亮的探头 */
    int up_state, down_state;     /* X8→X7→X6 / X1→X2→X3 走到第几步 */
    uint32_t up_t, down_t;
    uint32_t seq_cool_until;
    uint32_t gate_until;          /* 这段时间内不许登记反转 */
    uint32_t rev_started;         /* 反转开始的时刻 */
    uint32_t junction_until;
    uint32_t junction_start;      /* 什么时候真正开始拐 */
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

#if ISLAND_ENABLE
    /* 这里只负责留下"本拍新亮了哪些探头"，判定放到反转之后（反转优先）。 */
    {
        unsigned fm = (unsigned)track_mask() & 0xFFU;

        state.mask = fm;
        state.fresh = fm & ~state.prev_mask;
        state.prev_mask = fm;
    }
#endif

    /* X3+X6 保持窗口：速度不变，直接输出锁存值 */
    if ((int32_t)(state.x36_until - now) > 0) {
        drive(state.x36_left, state.x36_right, SLEW_NORMAL);
        return;
    }

    /* 反转保持中：X1 触发的转到 X5 亮为止；X8 触发的转到 X4 亮为止 */
    if ((int32_t)(state.rev_until - now) > 0) {
        unsigned rm = (unsigned)track_mask() & 0xFFU;
        /* 退出条件 = 线到了中间 且 已经离开触发它的那个外侧探头。
         * 只判"X4/X5 亮"是错的：直线上 X4/X5 本来就常亮，
         * 那样第一帧就判完成，反转根本转不动。 */
        int done = (state.rev_side > 0)
                   ? ((rm & REV_EXIT_LEFT)  && !(rm & 0x01U))   /* X4 亮且 X1 已灭 */
                   : ((rm & REV_EXIT_RIGHT) && !(rm & 0x80U));  /* X5 亮且 X8 已灭 */

        if ((now - state.rev_started) < REV_MIN_MS) done = 0;

        if (done == 0U) {
            drive(state.rev_left, state.rev_right, SLEW_NORMAL);
            return;
        }

        state.rev_until = 0;      /* 对侧探头看到线 → 退出反转 */
        state.pd_valid = 0;       /* 原地转过，旧位置作废，微分从零开始 */

        /* 反转是靠一侧轮子倒转实现的，退出时那侧轮子还在 -300 附近，
         * 斜坡限制要 80ms 才能把它拉回前进，这 80ms 就是"转过头"的来源。
         * 这里直接打到前进速度，绕过斜坡，立刻消掉角速度。 */
        state.left = STRAIGHT_PWM;
        state.right = STRAIGHT_PWM;
        motor_set(state.left, state.right);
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
                state.rev_started = now;
                state.pd_valid = 0;   /* 微分从零重新开始，别把转之前的旧账带进来 */
            }
        }
        else {
            drive(290, 290, SLEW_NORMAL);   /* 等待中：锁 220/220 */
            return;
        }
    }
#if ISLAND_ENABLE
    /* ---------- 岔口：按"新亮"的顺序判上岛 / 下岛（反转优先，这里放后面） ----------
     * 只认"新亮"（上升沿），同一拍最多推进一格，直角弯的"一起亮"不会连跳；
     * 起点还要满足"两条线"（中间亮 + 外侧亮），直角弯是单条黑块，不满足。
     */
    {
        unsigned fm = state.mask;
        unsigned fresh = state.fresh;

        if ((int32_t)(state.rev_until - now) > 0) {
            state.up_state = 0;          /* 反转正在执行，顺序判据让路 */
            state.down_state = 0;
        }
        else if ((int32_t)(state.seq_cool_until - now) > 0) {
            state.up_state = 0;
            state.down_state = 0;
        }
        else {
            if (state.up_state == 0) {
                if ((fresh & 0x80U) && (fm & 0x18U) && !(fm & 0x20U)) {
                    state.up_state = 1; state.up_t = now;
                    state.gate_until = now + GATE_MS;
                }
            }
            if (state.up_state == 1) {
                if (fresh & 0x40U) {
                    state.up_state = 2; state.up_t = now;
                    state.gate_until = now + GATE_MS;
                }
            }
            if (state.up_state == 2) {
                if (fresh & 0x20U) {
                    state.up_state = 0;
                    state.down_state = 0;
                    state.junction_dir = 1;
                    state.junction_start = now + ISLAND_DELAY_MS;
                    state.junction_until = state.junction_start + JUNCTION_MS;
                    state.seq_cool_until = now + SEQ_COOL_MS;
                    state.rev_pending = 0;
                    state.rev_until = 0;
                    state.ext_side = 0;
                }
            }
            if (state.up_state != 0 && (now - state.up_t) > SEQ_WINDOW_MS) {
                state.up_state = 0;
            }

            if (state.down_state == 0) {
                if ((fresh & 0x01U) && (fm & 0x18U)) {
                    state.down_state = 1; state.down_t = now;
                    state.gate_until = now + GATE_MS;
                }
            }
            if (state.down_state == 1) {
                if (fresh & 0x02U) {
                    state.down_state = 2; state.down_t = now;
                    state.gate_until = now + GATE_MS;
                }
            }
            if (state.down_state == 2) {
                if (fresh & 0x04U) {
                    state.down_state = 0;
                    state.up_state = 0;
                    /* 出岛也是右拐：绕一圈回来时主线在右侧，
                     * 左拐等于朝没有线的一侧打（实测直接冲出赛道）。 */
                    state.junction_dir = 1;
                    state.junction_start = now + ISLAND_DELAY_MS;
                    state.junction_until = state.junction_start + JUNCTION_MS;
                    state.seq_cool_until = now + SEQ_COOL_MS;
                    state.rev_pending = 0;
                    state.rev_until = 0;
                    state.ext_side = 0;
                }
            }
            if (state.down_state != 0 && (now - state.down_t) > SEQ_WINDOW_MS) {
                state.down_state = 0;
            }
        }

        if ((int32_t)(state.junction_until - now) > 0) {
            state.pd_valid = 0;      /* 拐弯期间不积累位置，微分每拍清零 */
            if ((int32_t)(now - state.junction_start) < 0) {
                drive(STRAIGHT_PWM, STRAIGHT_PWM, SLEW_NORMAL); /* 还没到拐点 */
                return;
            }
            if (state.junction_dir > 0) {
                drive(JUNCTION_LEFT, JUNCTION_RIGHT, SLEW_TURN);   /* 右拐 */
            }
            else {
                drive(JUNCTION_RIGHT, JUNCTION_LEFT, SLEW_TURN);   /* 左拐 */
            }
            return;
        }
    }
#endif

    if (!track_ok()) {
        state.pd_valid = 0;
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
        state.pd_valid = 0;
        state.cross_run = 0;
        state.cross_clear = 0;

        state.left = STRAIGHT_PWM;
        state.right = STRAIGHT_PWM;
        motor_set(state.left, state.right);
        return;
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
        i = CROSS_PWM;      /* 宽线和全黑都按十字的速度过 */
        drive(i, i, SLEW_NORMAL);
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

        /* X3 与 X6 同时亮 → 锁住当前速度 0.3s（跨过 X1/X8 的转弯动作，
         * 避免被误判成十字） */
        if ((m & 0x24U) == 0x24U) {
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
            /* 反置：左边传感器亮 → 加右轮、减左轮；右边亮 → 加左轮、减右轮 */
            {
                int base = state.curve_mode ? (STRAIGHT_PWM * 80 / 100) : STRAIGHT_PWM;

                state.left = base + rsum - ldec;
                state.right = base + lsum - rdec;
            }

            if (state.left < 0)  state.left = 0;
            if (state.right < 0) state.right = 0;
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

        /* 补丁：最外侧亮起后【延迟 200ms】才反转（避免误判瞬间就急转）
         * 但"两条线"的图案不登记：中间亮 + 最外侧亮 + 相邻一路是白的，
         * 这是岛口（主线 + 斜边），不是直角弯（直角是连成一片的黑块）。 */
        if ((int32_t)(state.gate_until - now) > 0) {
            state.ext_side = 0;      /* 岛序列在推进，暂时不许反转 */
        }
        else if (m & 0x01U) {
            if (state.ext_side != -1) {
                state.ext_side = -1;
            }
        }
        else if (m & 0x80U) {
            if (state.ext_side != 1) {
                state.ext_side = 1;
            }
        }
        else {
            state.ext_side = 0;
            /* 草稿不因 X1/X8 消失而作废（车主：写进去就是写进去了） */
        }

        /* 检测到 X1/X8：写入草稿（后续 X1/X8 变不变都不影响） */
        if (state.ext_side != 0 && state.rev_pending == 0
            && (int32_t)(state.seq_cool_until - now) <= 0) {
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
