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

/* 1 = 启用"上岛/下岛"顺序判据；出问题改成 0 重编，行为就完全回到基准版 */
#define ISLAND_ENABLE 1

enum {
    PERIOD_MS = 5,
    REV_HOLD_MS = 1500,      /* 反转的安全上限（正常情况下由“图案变化”提前退出） */
    REV_DELAY_MS = 35,      /* 草稿等待（80ms x 0.4m/s ≈ 32mm，冲出去的主要来源） */
    X36_HOLD_MS = 100,       /* X3+X6 同时亮：速度保持 100ms */
    PWM_MAX = 860,
    STRAIGHT_PWM = 280,      /* 直线基速（220 -> 250 -> 280，逐步提） */
    CROSS_PWM = 380,          /* 过十字/宽线：直线段，确认安全，可以快 */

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


    JUNCTION_MS = 220,       /* 下岛拐弯持续多久 */
    JUNCTION_IN_MS = 250,    /* 上岛拐弯持续多久（200 稍短，回 250） */
    ISLAND_UP_DELAY_MS = 0,     /* 上岛：序列齐了立即拐（实测这样最丝滑） */
    ISLAND_DOWN_DELAY_MS = 250, /* 下岛：保留 250ms，动它下岛序列就不触发了 */
    ISLAND_START_CROSSES = 2, /* 前两个十字之前不启用岛判据 */
    ISLAND_RUNUP_TICKS = 30,  /* 认岛前要先连续 150ms 走在窄中线上（直行助跑） */
    PATTERN_FRAMES = 3,       /* 分离双线图案要连续 15ms 才算 */
    ISLAND_MIN_MS = 2000,     /* 进岛后至少待 2s 才允许判出岛 */
    ISLAND_COOL_MS = 1500,    /* 出岛后 1.5s 内不再认新入口 */
    ISLAND_CLEAR_MS = 350,    /* 下岛后窄线清场时间（800 会把第二个岛锁死） */
    SEQ_WINDOW_MS = 700,      /* 序列必须在这段时间内走完（高速下放宽） */
    AFTER_STRAIGHT_MS = 400,  /* 出岛后强制直走的时长（300 还不够长） */
    AFTER_STRAIGHT_PWM = 680, /* 出岛后那段直线（480 -> 680，再快） */
    COUNTER_MS = 0,           /* 反打关掉：有短接刹车后它只剩干扰（抖两下的来源） */
    COUNTER_PWM = 220,        /* 反打的力度 */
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
    unsigned mask;
    int last_dir;
    int curve_mode;      /* 1 = 弯道模式（多边形/缓弯） */
    int curve_in_cnt, curve_out_cnt;
    uint32_t rev_until;      /* 反转保持到什么时候 */
    uint32_t ext_since;      /* 最外侧开始亮的时刻 */
    uint32_t x36_until;      /* X3+X6 期间的速度保持到什么时候 */
    uint32_t rev_cool_until; /* 弧线结束后这段时间内不再登记新的转弯 */
    int last_side;           /* 最后看到的线在哪边：-1 左 / +1 右 */
    uint32_t rev_lost_at;    /* 草稿被"取消转弯"取消的时刻（用于恢复） */
    int rev_lost_side;
    uint32_t center_since;   /* X4/X5 连续亮的起点 */
    uint32_t center_lost_at; /* 中间两路灭掉的时刻 */
    int center_ok;
    uint32_t rev_started;    /* 这次弧线开始的时刻 */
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
    int wide_run, wide_latched, wides;   /* 宽线事件，只用来决定岛判据何时启用 */
    int islands_up;                      /* 已经上过几个岛 */
    int x27_run;                         /* X2+X7 连续帧数（去抖） */
    int at_cross;                        /* 1 = 确认压在十字上 */
    uint32_t cross_at;                   /* 最近一次确认十字的时刻 */
    int cross_lock;                      /* 1 = 十字锁：看到 X2+X7 一帧就上锁 */
    int narrow_run;                      /* 连续窄线帧数，够了才解锁 */
    unsigned prev_mask;           /* 上一拍的灰度，用来找"新亮"的探头 */
    unsigned fresh;               /* 本拍新亮的探头 */
    int runup;                    /* 连续窄中线帧数（进岛前的直行助跑） */
    int seq_state;                /* 上岛 V 型序列走到第几步 */
    int dseq_state;               /* 下岛 X1→X2→X3 走到第几步 */
    uint32_t seq_t;               /* 上一步的时刻 */
    uint32_t straight_until;      /* 拐完之后强制直走到什么时候 */
    uint32_t counter_until;       /* 直角转完"反打一下"到什么时候 */
    int counter_left, counter_right;
    int up_seen, down_seen;       /* 分离双线图案的连续帧数 */
    uint32_t island_since;        /* 进岛时刻 */
    uint32_t exit_cool_until;     /* 出岛冷却到什么时候 */
    uint32_t junction_until;
    uint32_t junction_start;      /* 什么时候真正开始拐 */
    int junction_ms;              /* 这次拐多久（上岛 / 下岛不同） */
    int junction_dir;             /* +1 = 右拐上岛，-1 = 左拐下岛 */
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

    /* 每拍默认恢复"滑行"；只有岛上差速拐那一拍会临时打开短接刹车。
     * 这样任何提前 return 的分支都不会把刹车状态遗留到下一步。 */
    motor_set_brake(0);

    /* 一拍只读一次灰度：fresh、mask、at_cross 必须来自同一次读数，
     * 否则两次读数之间跳变会让"新亮"和"十字"对不上。 */
    m = (unsigned)track_mask() & 0xFFU;
    state.mask = m;
#if ISLAND_ENABLE
    state.fresh = m & ~state.prev_mask;
    state.prev_mask = m;
#endif

    /* ---------- 上/下岛拐弯：最高优先级 ----------
     * 放在最前面，任何状态（X1/X8 反转、X3+X6 锁速、十字、循迹）都不能打断它。
     * 之前它在后面，出岛拐弯会被反转/锁速抢先，表现为"下岛不利索"。
     */
    if ((int32_t)(state.junction_until - now) > 0) {
        state.pd_valid = 0;
        if ((int32_t)(now - state.junction_start) < 0) {
            drive(STRAIGHT_PWM, STRAIGHT_PWM, SLEW_NORMAL);
            return;
        }
        if (state.junction_dir > 0) {
            drive(JUNCTION_LEFT, JUNCTION_RIGHT, SLEW_TURN);
        }
        else {
            drive(JUNCTION_RIGHT, JUNCTION_LEFT, SLEW_TURN);
        }
        return;
    }

    /* ---------- X4/X5 全灭 + 外侧压线：立即反转（优先级仅次于上下岛拐弯） ----------
     * 车主的要求：只要中线两路都不亮，别等草稿，马上转。
     */
    if ((m & 0x18U) == 0U && !state.in_island && !state.cross_lock
        && !state.need_clear
        && (int32_t)(state.junction_until - now) <= 0
        && (int32_t)(state.rev_until - now) <= 0
        && (int32_t)(state.rev_cool_until - now) <= 0
        && (state.rev_pending || (m & 0x81U) != 0U)) {
        int side = 0;

        if (m & 0x01U)      side = -1;
        else if (m & 0x80U) side = 1;
        else if (state.rev_lost_side != 0) side = state.rev_lost_side;

        if (side != 0) {
            state.rev_pending = 0;
            state.rev_discard = 0;
            state.rev_until = now + 0x7FFFFFFFU;
            state.rev_started = now;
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

    /* X3+X6 保持窗口：速度不变，直接输出锁存值 */
    if ((int32_t)(state.x36_until - now) > 0) {
        drive(state.x36_left, state.x36_right, SLEW_NORMAL);
        return;
    }

    /* 反转保持中：左转（X1 触发）转到 X4 亮退出；右转（X8 触发）转到 X5 亮退出 */
    if ((int32_t)(state.rev_until - now) > 0) {
        unsigned rm = (unsigned)track_mask() & 0xFFU;
        int done = (state.rev_side > 0) ? (rm & REV_EXIT_LEFT)
                                        : (rm & REV_EXIT_RIGHT);

        /* 起转的前 60ms 一律不认退出：弧线刚开始时线往往还压在 X4/X5 上，
         * 不屏蔽就会第一帧就"到位"，车只转了一点点。 */
        if ((now - state.rev_started) < REV_MIN_EXIT_MS) {
            done = 0;
        }
        /* 兜底：最多转 500ms，找不到退出点也不能画大圈 */
        if ((now - state.rev_started) > REV_MAX_MS) {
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
        if (COUNTER_MS > 0) {
            if (state.rev_side > 0) {          /* 刚才向左转，现在向右打 */
                state.counter_left  = COUNTER_PWM;
                state.counter_right = -COUNTER_PWM;
            }
            else {
                state.counter_left  = -COUNTER_PWM;
                state.counter_right = COUNTER_PWM;
            }
            state.counter_until = now + COUNTER_MS;
        }
    }

    /* 直角转正：反打一小下，把残余角速度刹住 */
    if ((int32_t)(state.counter_until - now) > 0) {
        drive(state.counter_left, state.counter_right, SLEW_TURN);
        return;
    }

    /* 十字：X2 与 X7 同时亮，或者黑点数 >= 6。
     * 直角弯最宽也就 5 路（X1~X5），十字一般 6~8 路；两条并联保证
     * 斜着过、线偏一点也能认出来，同时不会把直角误当十字。
     * 连续 3 帧才确认（去抖）。 */
    {
        int rcw = 0;
        int kw;

        for (kw = 0; kw < 8; kw++) {
            if (m & (1u << kw)) rcw++;
        }

        if (((m & 0x42U) == 0x42U) || (rcw >= 6)) {
            if (state.x27_run < 3) state.x27_run++;
        }
        else {
            state.x27_run = 0;
        }
    }
    state.at_cross = (state.x27_run >= 3) ? 1 : 0;
    if (state.at_cross) {
        state.cross_at = now;
    }

    /* 十字锁：单帧看到 X2+X7 就上锁（不等 3 帧，斜过也能抓住），
     * 解锁条件改成"连续 5 帧窄线（<=2 路）"。
     * 上锁时立刻撤销还没开始执行的岛拐弯——这是"过十字仍右拐"的根因。 */
    {
        int rc0 = 0;
        int kk;

        for (kk = 0; kk < 8; kk++) {
            if (m & (1u << kk)) rc0++;
        }

        /* 强信号（>=6 路黑）单帧就上锁；弱信号（X2+X7）要连续 3 帧，
         * 否则多段直角里晃一下就把十字锁打开、把反转吃掉。 */
        if ((rc0 >= 6) || state.at_cross) {
            state.cross_lock = 1;
            state.narrow_run = 0;
            state.runup = 0;
            state.up_seen = 0;
            state.down_seen = 0;
            if ((int32_t)(state.junction_start - now) > 0) {
                state.junction_until = 0;
                state.junction_start = 0;
            }
        }
        else if (state.cross_lock) {
            if (rc0 <= 2) {
                if (state.narrow_run < 5) state.narrow_run++;
            }
            else {
                state.narrow_run = 0;
            }
            if (state.narrow_run >= 5) {
                state.cross_lock = 0;
            }
        }
    }

    /* 草稿等待期：每拍都看灰度
     *   · 期间读到 X3==X6  → 舍去草稿
     *   · 满 200ms        → 执行草稿
     *   · 其它             → 速度锁 220/220 等 */
    if (state.rev_pending) {
        if (state.cross_lock) {
            /* 认出十字就立刻撤销草稿，不再等满延迟：
             * 这样延迟可以保持很短（不跑远、不过头），
             * 十字也不会被当成直角去原地转。 */
            state.rev_lost_at = now;          /* 记一笔，万一是真直角要能恢复 */
            state.rev_lost_side = state.ext_side;
            state.rev_pending = 0;
            state.rev_discard = 0;
        }
        else if ((now - state.rev_at) >= REV_DELAY_MS) {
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
            drive(DRAFT_PWM, DRAFT_PWM, SLEW_NORMAL);   /* 等待期先减速，别直冲 */
            return;
        }
    }
#if ISLAND_ENABLE
    /* ---------- 岔口（岛）：按"图案 + 持续时间"判，不再用上升沿顺序 ----------
     * 思路来自 wyx688/Debug- MAX-MPU1.9 的环岛状态机，去掉 IMU 和地图窗口：
     *   1) 直行助跑：连续 150ms 走在窄中线上，才允许认岛（弯道里认不出来）
     *   2) 认岛图案：中间有黑 + 最外侧亮 + 相邻一路是白的（"两条线"）
     *      连续 15ms 才算，斜着过、抖一下都不算
     *   3) 十字/宽黑带（cross_lock 或 >=6 路黑）一律不认
     *   4) 出岛：进岛满 2s 后出现镜像图案并持续 15ms
     *   5) 出岛后 800ms 冷却，防止刚下来又被判上去
     */
    {
        unsigned fm = state.mask;
        int rc = 0;
        int kb;
        int narrow_center;
        int right_split;
        int left_split;
        int blur;

        for (kb = 0; kb < 8; kb++) {
            if (fm & (1u << kb)) rc++;
        }

        narrow_center = (rc <= 3) && ((fm & 0x18U) != 0U);
        right_split = (((fm & 0x18U) != 0U) && (fm & 0x80U) && !(fm & 0x20U));
        left_split  = (((fm & 0x18U) != 0U) && (fm & 0x01U) && !(fm & 0x04U));
        /* 岛上不认"宽黑带/十字锁"：出岛岔口很容易同时压到 6 路以上，
         * 那样会整段跳过下岛判定（第二个岛下不来的原因）。 */
        blur = ((state.cross_lock || rc >= 6) && !state.in_island) ? 1 : 0;

        if (blur) {
            state.runup = 0;
            state.up_seen = 0;
            state.down_seen = 0;
            if (state.at_cross && !state.need_clear
                && (int32_t)(state.junction_start - now) > 0) {
                state.junction_until = 0;      /* 撤销还没开始执行的拐弯 */
                state.junction_start = 0;
            }
        }
        else {
            if (narrow_center) {
                if (state.runup < ISLAND_RUNUP_TICKS) state.runup++;
            }
            else {
                state.runup = 0;
            }

            if (right_split) {
                if (state.up_seen < PATTERN_FRAMES) state.up_seen++;
            }
            else {
                state.up_seen = 0;
            }

            if (left_split) {
                if (state.down_seen < PATTERN_FRAMES) state.down_seen++;
            }
            else {
                state.down_seen = 0;
            }

            /* 岛口 V 型序列：X8→X7→X6 再回到 X7→X8。
             * 只有"进去又出来"这种图案才会在岛口出现，抓到就等于确认在岛旁。 */
            {
                unsigned fresh = state.fresh;

                if (!state.in_island && !state.cross_lock) {
                    /* 用顺序 if：同一拍 X7/X6 一起亮也能连跳两级。
                     * else-if 每拍只进一级，高速下很容易漏步。 */
                    if (state.seq_state == 0) {
                        if (fresh & 0x80U) { state.seq_state = 1; state.seq_t = now; }
                    }
                    if (state.seq_state == 1) {
                        if (fresh & 0x40U) { state.seq_state = 2; state.seq_t = now; }
                    }
                    if (state.seq_state == 2) {
                        if (fresh & 0x20U) { state.seq_state = 3; state.seq_t = now; }
                    }
                    if (state.seq_state == 3) {
                        if (fresh & 0x40U) { state.seq_state = 4; state.seq_t = now; }
                    }
                    if (state.seq_state == 4) {
                        if (fresh & 0x80U) { state.seq_state = 5; state.seq_t = now; }
                    }
                    if (state.seq_state != 0 && (now - state.seq_t) > SEQ_WINDOW_MS) {
                        state.seq_state = 0;
                    }
                }
                else {
                    state.seq_state = 0;
                }
            }

            /* 下岛序列：X1/X2/X3 都亮过就算（只在岛上判） */
            {
                if (state.in_island
                    && (now - state.island_since) >= ISLAND_MIN_MS) {
                    /* 进岛满 ISLAND_MIN_MS 才开始收：进岛那一下会扫过 X1~X3，
                     * 不收就会立刻锁死 dseq，把岛内差速拐全挡住。
                     * 集齐用"电平"，不要求顺序（斜着出岛、抖动都算）。 */
                    if ((m & 0x07U) != 0U
                        && (state.dseq_state != 0 || (m & 0x01U))) {
                        if (state.dseq_state == 0) {
                            state.seq_t = now;
                        }
                        state.dseq_state |= (int)(m & 0x07U);
                    }
                    if (state.dseq_state != 0
                        && (now - state.seq_t) > SEQ_WINDOW_MS) {
                        state.dseq_state = 0;
                    }
                }
                else {
                    state.dseq_state = 0;
                }
            }

            /* 下岛之后要先在窄线上走够一段时间，确认真的离开了岛口，
             * 否则出岛那一刻 V 型序列会立刻把车又判成"上岛"。 */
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
                    && state.wides >= ISLAND_START_CROSSES
                    && (int32_t)(state.exit_cool_until - now) <= 0
                    && (int32_t)(state.junction_until - now) <= 0
                    && state.seq_state == 5
                    && (now - state.seq_t) <= SEQ_WINDOW_MS) {
                    state.in_island = 1;
                    state.islands_up++;
                    state.dseq_state = 0;      /* 进岛那一下会扫过 X1~X3，别当成出岛 */
                    state.island_since = now;
                    state.seq_state = 0;
                    state.runup = 0;
                    state.up_seen = 0;
                    state.down_seen = 0;
                    state.junction_dir = 1;
                    state.junction_ms = JUNCTION_IN_MS;
                    state.junction_start = now + ISLAND_UP_DELAY_MS;
                    state.junction_until = state.junction_start + state.junction_ms;
                    state.straight_until = state.junction_until + AFTER_STRAIGHT_MS;
                    if (state.rev_pending) {
                        state.rev_lost_at = now;
                        state.rev_lost_side = state.ext_side;
                    }
                    state.rev_pending = 0;
                    state.rev_until = 0;
                    state.ext_side = 0;
                }
            }
            else {
                if ((now - state.island_since) >= ISLAND_MIN_MS
                    && state.dseq_state == 7
                    && (now - state.seq_t) <= SEQ_WINDOW_MS) {
                    state.in_island = 0;
                    state.island_since = 0;
                    state.exit_cool_until = now + ISLAND_COOL_MS;
                    state.need_clear = 1;      /* 必须先离开岛口 */
                    /* 出岛拐完 300ms 内不许反转：落地那一刻 X4/X5 常是灭的，
                     * 不挡的话"中线全灭立即反转"会立刻把车拉回岛里。 */
                    state.island_turn_until = 0;   /* 锁死：下岛瞬间掐掉残留的差速拐 */
                    state.clear_since = 0;
                    state.seq_state = 0;
                    state.dseq_state = 0;
                    state.runup = 0;
                    state.up_seen = 0;
                    state.down_seen = 0;
                    state.junction_dir = 1;
                    state.junction_ms = JUNCTION_MS;
                    state.junction_start = now + ISLAND_DOWN_DELAY_MS;
                    state.junction_until = state.junction_start + state.junction_ms;
                    state.straight_until = state.junction_until + AFTER_STRAIGHT_MS;
                    state.rev_cool_until = state.junction_until + 300;
                    if (state.rev_pending) {
                        state.rev_lost_at = now;
                        state.rev_lost_side = state.ext_side;
                    }
                    state.rev_pending = 0;
                    state.rev_until = 0;
                    state.ext_side = 0;
                }
            }
        }

        /* 差速拐必须让位给"上/下岛拐弯"：上岛触发时 X8 正亮，
         * 不挡的话它会把 480/-200 的上岛拐整个盖掉。 */
        /* 岛上遇到 X1/X8：不反转，改成"一侧保持原速、另一侧归零"的差速拐。
         * 直接看 mask，不走 ext_side —— 岛口的"两条线"图案会被上面的
         * 排除规则清掉 ext_side，导致 X8 的差速根本不触发。 */
        if (state.in_island
            && !state.need_clear
            && (int32_t)(state.junction_until - now) <= 0
            && (int32_t)(state.island_turn_until - now) <= 0) {
            /* 岛上只会右转，X1 不参与（X1 留给下岛序列判定）。 */
            if (m & 0xC0U) {                   /* X8 或 X7 → 右转：左轮原速、右轮 0 */
                state.island_turn_l = ISLAND_TURN_FAST;
                state.island_turn_r = ISLAND_TURN_SLOW;
                state.island_turn_until = now + ISLAND_TURN_MS;
            }
        }

        if ((int32_t)(state.island_turn_until - now) > 0
            && (int32_t)(state.junction_until - now) <= 0) {
            /* 内轮给 0 在 TB6612 上是"滑行"，会被地面拖着继续转；
             * 打开短接刹车，内轮才真的停住。 */
            motor_set_brake(1);
            drive(state.island_turn_l, state.island_turn_r, 1000);  /* 大 step = 瞬发 */
            return;
        }
        if ((int32_t)(state.straight_until - now) > 0
            && (int32_t)(state.junction_until - now) <= 0) {
            /* 只要线还压在中间才继续直走；线一偏（到弯了）立刻交回循迹，
             * 否则上岛后的第一个 120° 弯会被这段强制直行"吃掉"。 */
            if ((m & 0x18U) != 0U) {
                int sp = (state.in_island == 0) ? AFTER_STRAIGHT_PWM : STRAIGHT_PWM;

                drive(sp, sp, SLEW_NORMAL);   /* 拐完强制直走 */
                return;
            }
            state.straight_until = 0;
        }

    }
#endif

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

        /* 全部探头灭：立即朝"最后亮过的 X1/X8 方向"原地反转。
         * 岛上不执行：六边形顶点处会短暂全灭，那里必须让差速逻辑接管。 */
        if (state.last_side != 0 && !state.in_island && !state.cross_lock
            && !state.need_clear) {
            state.rev_pending = 0;
            state.rev_discard = 0;
            state.rev_until = now + 0x7FFFFFFFU;
            state.rev_started = now;
            if (state.last_side < 0) {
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

        state.left = STRAIGHT_PWM;
        state.right = STRAIGHT_PWM;
        motor_set(state.left, state.right);
        return;
    }
    state.searching = 0;

    /* 十字：X3 与 X6 同时亮（轴对称的一对，在中心两侧各隔一路）。
     * 和上面"作废反转草稿"、下面"X3+X6 锁速直行"用的是同一个信号，
     * 三处口径一致。 */
    /* 宽线事件：只用于"岛判据何时启用"，和对外的十字判据解耦。
     * 计数点变了不会再把岛的启用时机带偏。 */
    if (count >= 5 && !state.wide_latched) {
        if (++state.wide_run >= 3) {
            state.wide_run = 0;
            state.wide_latched = 1;
            state.wides++;
        }
    }
    else {
        state.wide_run = 0;
    }
    if (state.wide_latched && count <= 2) {
        state.wide_latched = 0;
    }

    cross = state.at_cross;

    /* 两岛之间没有十字，只有直角和弧：在上过 1 个岛、还没上第 2 个之前
     * 不计数，避免把直角误当十字把 5 次配额用光、提前停车。 */
    if (cross && state.islands_up == 1) {
        state.cross_run = 0;
    }
    else if (cross && !state.cross_latched) {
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

        /* X3 与 X6 同时亮 → 锁住当前速度 0.3s（跨过 X1/X8 的转弯动作，
         * 避免被误判成十字） */
        if (state.at_cross) {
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
                int base;

                /* 长直道识别：X4/X5 连续亮 2s，说明一直贴着中线，提速。 */
                if ((m & 0x18U) != 0U) {
                    if (!state.center_ok) {
                        /* 短灭（<CENTER_GAP_MS）再亮时不重新计时，
                         * 否则直道上抖一下 2s 就要重来，永远提速不了。 */
                        if (!(state.center_lost_at != 0
                              && (now - state.center_lost_at) < CENTER_GAP_MS)) {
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

                if (state.curve_mode) {
                    base = STRAIGHT_PWM * 80 / 100;
                }
                else {
                    base = STRAIGHT_PWM;
                }

                state.left = base + rsum - ldec;
                state.right = base + lsum - rdec;
            }

            if (state.left < 0)  state.left = 0;
            if (state.right < 0) state.right = 0;
        }

        /* 长直道提速：两轮同时加同一个量，差速不变。
         * 不放在 base 里，是因为 curve_mode 可能一直挂着，那样永远提速不了。 */
        if (state.center_ok
            && (now - state.center_since) > BOOST_AFTER_MS) {
            state.left  += BOOST_DELTA;
            state.right += BOOST_DELTA;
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
        /* 只在"正在认岛（V 序列进行中）或在岛上"时才用两条线排除反转，
         * 否则上岛前的普通直角弯会被它挡住、变成差速转而不是反转。 */
        if ((state.in_island || state.seq_state != 0)
            && (m & 0x18U) != 0U
            && (((m & 0x80U) && !(m & 0x20U))
                || ((m & 0x01U) && !(m & 0x04U)))) {
            state.ext_side = 0;
        }
        else if (m & 0x01U) {
            state.last_side = -1;
            if (state.ext_side != -1) {
                state.ext_side = -1;
                state.ext_since = now;
            }
        }
        else if (m & 0x80U) {
            state.last_side = 1;
            if (state.ext_side != 1) {
                state.ext_side = 1;
                state.ext_since = now;
            }
        }
        else {
            state.ext_side = 0;
            /* 草稿不因 X1/X8 消失而作废（车主：写进去就是写进去了） */
        }

        /* 保底：刚才的直角草稿被"取消转弯"撤掉了，但随后 X4/X5 全灭
         * （车已经不在线上），说明那次取消是误判，把直角反转恢复回来。 */
        if (!state.in_island
            && state.rev_lost_at != 0
            && (now - state.rev_lost_at) < 1000
            && (m & 0x18U) == 0U
            && state.rev_pending == 0
            && (int32_t)(state.rev_until - now) <= 0) {
            int side = state.rev_lost_side;

            if (side == 0) {
                if (m & 0x01U)      side = -1;
                else if (m & 0x80U) side = 1;
            }

            if (side != 0) {
                /* 直接执行，不再走草稿（车主：X4/X5 全灭就直接转）。 */
                state.rev_pending = 0;
                state.rev_discard = 0;
                state.rev_until = now + 0x7FFFFFFFU;
                state.rev_started = now;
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
            state.rev_lost_at = 0;
            state.rev_lost_side = 0;
        }

        /* 检测到 X1/X8：写入草稿（后续 X1/X8 变不变都不影响） */
        if (state.ext_side != 0 && state.rev_pending == 0
            && !state.in_island                /* 岛上不反转，六边形靠差速走 */
            && (int32_t)(state.junction_until - now) <= 0
            && (int32_t)(state.rev_cool_until - now) <= 0) {
            state.rev_pending = 1;
            state.rev_discard = 0;
            state.rev_at = now;

            /* 回到"原地反转"：一侧轮子倒转，转得准、半径最小。
             * 弧线版本（两轮都前进）参数太难调，已放弃。 */
            if (state.ext_side == -1) {          /* X1 → 左轮倒转，原地左转 */
                state.rev_left = -REV_PWM;
                state.rev_right = REV_PWM;
                state.rev_side = 1;
            }
            else {                               /* X8 → 右轮倒转，原地右转 */
                state.rev_left = REV_PWM;
                state.rev_right = -REV_PWM;
                state.rev_side = -1;
            }
        }
    }

    drive(state.left, state.right, SLEW_NORMAL);
}
