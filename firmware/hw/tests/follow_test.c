/* 主机回放测试。把 GPIOC、时间、灰度和电机替换为内存中的模拟设备。 */
#include <assert.h>
#include <stdio.h>
#include "regs.h"

static GPIO_TypeDef gpio;
#undef GPIOC
#define GPIOC (&gpio)
#include "../src/follow.c"

static uint32_t clock_ms;
static int mask, ok, left, right, led1, led2;

uint32_t millis(void) { return clock_ms; }
void delay_ms(uint32_t ms) { clock_ms += ms; }
int track_mask(void) { return mask; }
int track_ok(void) { return ok; }
void led1_set(int on) { led1 = on; }
void led2_set(int on) { led2 = on; }
void motor_set(int l, int r) { left = l; right = r; }
void motor_stop(void) { motor_set(0, 0); }

static void start(void)
{
    ok = 1;
    follow_start();
    assert(follow_running() && !follow_finished());
}

static void frame(int sensors)
{
    clock_ms += PERIOD_MS;
    mask = sensors;
    follow_tick(PERIOD_MS);
}

static void hold(int sensors, int ms)
{
    for (int i = 0; i < ms; i += PERIOD_MS) frame(sensors);
}

static void crossing(void)
{
    hold(0xff, 30);
    hold(0x18, 60);
}

static void check_straight(int boosted)
{
    int base = STRAIGHT_PWM + 180 + (boosted ? BOOST_DELTA : 0);
    int trim = RIGHT_TRIM_STRAIGHT + (boosted ? BOOST_TRIM_EXTRA : 0);
    start();
    hold(0x18, boosted ? BOOST_AFTER_MS + 50 : 50);
    assert(left == base && right == base + trim);

    for (int i = 0; i < 20; ++i) {
        frame(0x08);
        assert(left == base && right == base + trim);
        frame(0x10);
        assert(left == base && right == base + trim);
    }
    for (int side = -1; side <= 1; side += 2) {
        int single = side < 0 ? 0x08 : 0x10;
        frame(0x18);
        assert(left == base && right == base + trim);
        hold(single, 10);
        assert(left == base && right == base + trim);
        frame(CENTER);
        hold(single ^ CENTER, 10);
        assert(left == base && right == base + trim);
        hold(single, 10);    /* 反侧两帧不能带入本侧 */
        assert(left == base && right == base + trim);
        for (int i = 1; i <= 8; ++i) {
            frame(single);
            int correction = i * CENTER_STEP_PWM;
            if (correction > 10 * CENTER_KP) correction = 10 * CENTER_KP;
            assert(left - right + trim == side * correction);
        }
        frame(single ^ CENTER);
        assert(left == base && right == base + trim);
    }
    if (!boosted) {
        for (int failed = 0; failed <= 1; ++failed) {
            frame(CENTER);
            hold(0x10, 10);
            ok = !failed;
            frame(0);             /* 全灭和通信失败都打断连续确认 */
            ok = 1;
            frame(0x10);
            assert(left == base && right == base + trim);
        }
    }
}

static void check_bend(int side)
{
    const int left_masks[] = {0x08, 0x0c, 0x04, 0x06, 0x02};
    const int right_masks[] = {0x10, 0x30, 0x20, 0x60, 0x40};
    const int *sensors = side < 0 ? left_masks : right_masks;
    const int target[] = {50, 180, 310, 440, 560};
    const int first[] = {0, 78, 148, 218, 288};
    int single = side < 0 ? 0x08 : 0x10;
    start();
    for (int i = 0; i < 5; ++i) {
        int m = sensors[i];
        frame(CENTER);
        frame(m);
        assert(left - right + RIGHT_TRIM_STRAIGHT == side * first[i]);
        hold(m, 40);
        assert(left - right + RIGHT_TRIM_STRAIGHT == side * target[i]);
        assert(left >= INNER_MIN_PWM && right >= INNER_MIN_PWM);
        assert(left <= PWM_MAX && right <= PWM_MAX && !state.rev_side);
    }

    /* 逐拍向外扫时，不能因只剩 X2/X7 而减小差速。 */
    hold(CENTER, BOOST_AFTER_MS + 50);
    assert(left == CENTER_PWM + BOOST_DELTA);
    int last = -1;
    for (int i = 0; i < 5; ++i) {
        int m = sensors[i];
        frame(m);
        int trim = RIGHT_TRIM_STRAIGHT + (i == 0 ? BOOST_TRIM_EXTRA : 0);
        int turn = side * (left - right + trim);
        assert(turn > last && turn <= target[i]);
        if (i == 1) assert(!state.center_ok && turn == first[1]);
        last = turn;
    }
    frame(single);           /* 从外侧回中，立即撤掉之前的大差速 */
    assert(left == CENTER_PWM && right == left + RIGHT_TRIM_STRAIGHT);
    frame(single ^ CENTER);
    assert(left == CENTER_PWM && right == left + RIGHT_TRIM_STRAIGHT);
    frame(CENTER);
    assert(left == CENTER_PWM && right == left + RIGHT_TRIM_STRAIGHT);
    hold(CENTER, BOOST_AFTER_MS + 2 * PERIOD_MS);
    assert(left == CENTER_PWM + BOOST_DELTA);
}

static void check_cross_confirmation(void)
{
    start();
    hold(0x42, 60);             /* X2 + X7 单独亮不能计数 */
    hold(0xdb, 60);             /* 六路分散压黑，中间有缺口 */
    assert(!state.cross_lock && !state.cross_total);
    hold(0x18, 60);
    hold(0x7e, 50);             /* 中间六路连亮也不能计数 */
    assert(!state.cross_lock && !state.cross_total);
    frame(0xff);
    assert(!state.cross_lock && !state.cross_total);
    frame(0x42);                /* 弱信号打断连续复核 */
    frame(0xff);
    assert(!state.cross_lock && !state.cross_total);
    frame(0x7f);
    assert(state.cross_lock && state.cross_total == 1);
    hold(0xff, 100);
    assert(state.cross_total == 1);
    hold(0x18, 60);
    frame(0xff);
    ok = 0;
    frame(0);
    ok = 1;
    frame(0xff);
    assert(!state.cross_lock && state.cross_total == 1 && !led2);
    frame(0xef);                /* 七路压黑，容许一个探头漏读 */
    assert(state.cross_total == 2 && led2);

    for (int side = -1; side <= 1; side += 2) {
        start();
        hold(side < 0 ? 0x3f : 0xfc, 30);
        frame(side < 0 ? 0x01 : 0x80);
        assert(!state.cross_lock && !state.cross_total);
        assert(left == side * REV_PWM && right == -left);
        frame(0xff);            /* 强信号先暂停误转，单帧不计数 */
        assert(left == CROSS_PWM && right == CROSS_PWM && !state.cross_total);
        frame(side < 0 ? 0x01 : 0x80);
        assert(left == side * REV_PWM && right == -left);
        frame(0x7f);
        frame(0xfe);
        assert(state.cross_lock && state.cross_total == 1);
        assert(left > 0 && right > 0);

        start();
        frame(0x18);
        hold(side < 0 ? 0x01 : 0x80, EDGE_PROBE_MS);
        assert(left > 0 && right > 0);
        frame(0xfe);
        assert(left == CROSS_PWM && right == CROSS_PWM);
        frame(0xff);
        assert(state.cross_total == 1 && !state.rev_side && !state.counter_side);
    }
}

static void check_corner_after_cross(int side)
{
    int outer = side < 0 ? 0x01 : 0x80;
    int half = side < 0 ? 0x0f : 0xf0;

    for (int gap = 0; gap <= 30; gap += PERIOD_MS) {
        start();
        crossing();
        hold(0xff, 30);
        hold(0x18, gap);
        frame(half | 0x18);     /* 左侧 X1~X5 或右侧 X4~X8 */
        frame(outer);
        frame(0);
        assert(!led1 && state.cross_total == 2);
        if (gap >= 10) assert(left == side * REV_PWM && right == -left);
        else assert(left > 0 && right > 0); /* 十字尾部或只有一帧窄线 */
    }

    start();
    crossing();
    hold(0xff, 30);
    hold(0x18, 10);
    frame(outer | 0x18);        /* 分离图案不能提前解锁上岛 */
    assert(!led1 && left > 0 && right > 0);
    hold(0xff, 30);             /* 同一个十字短暂变窄，不能重复计数 */
    assert(state.cross_total == 2 && state.cross_lock);
    hold(0x18, 10);
    frame(half);
    hold(0, LOST_REV_MS + PERIOD_MS);
    assert(left == side * REV_PWM && right == -left);
}

static void check_lost_turn(int side)
{
    int wide = side < 0 ? 0x1f : 0xf8;
    int inner = side < 0 ? 0x04 : 0x20;
    start();
    hold(wide, REV_DELAY_MS);  /* 原 35ms 等待到期也不能跳过全灭确认 */
    frame(0);
    assert(left > 0 && right > 0);
    frame(0);
    assert(left > 0 && right > 0);
    frame(0);
    assert(left == side * REV_PWM && right == -left);

    start();
    frame(inner);             /* 高速扫过 X3/X6，没采到最外沿 */
    hold(0, 10);
    assert(left > 0 && right > 0);
    frame(0);
    assert(left == side * REV_PWM && right == -left);

    start();
    frame(wide);
    hold(0, 10);
    frame(0x18);              /* 见线时取消，不能把转向带到下一处断路 */
    hold(0, 30);
    assert(left == STRAIGHT_PWM && right == left + RIGHT_TRIM_STRAIGHT);

    start();
    frame(inner);
    frame(0);
    ok = 0;
    frame(0);
    ok = 1;
    hold(0, 20);
    assert(left > 0 && right > 0);
}

static void check_counter(int side, int m)
{
    for (int ms = 0; ms < COUNTER_MS; ms += PERIOD_MS) {
        assert(left == -side * COUNTER_PWM && right == -left);
        frame(m);
    }
    assert(left > 0 && right > 0 && !state.counter_side);
}

static void check_counter_interrupt(void)
{
    if (!COUNTER_MS) return;
    start();
    hold(0x01, EDGE_PROBE_MS + PERIOD_MS);
    hold(0x18, REV_MIN_EXIT_MS);
    assert(state.counter_side == 1);
    frame(0x7f);
    assert(!state.counter_side && left == CROSS_PWM && right == CROSS_PWM);
    frame(0xff);
    assert(state.cross_total == 1 && !state.rev_side);

    start();
    hold(0x80, EDGE_PROBE_MS + PERIOD_MS);
    hold(0x18, REV_MIN_EXIT_MS);
    assert(state.counter_side == -1);
    ok = 0;
    frame(0);
    assert(!state.counter_side && !left && !right);
    ok = 1;
    frame(0x18);
    assert(left > 0 && right > 0);
}

static void check_successive_corners(int side)
{
    start();
    hold(side < 0 ? 0x01 : 0x80, EDGE_PROBE_MS + PERIOD_MS);
    assert(left == side * REV_PWM && right == -left);
    hold(0x18, REV_MIN_EXIT_MS);
    check_counter(side, 0x18);
    frame(side < 0 ? 0x01 : 0x80); /* 刚出弯的残留信号不能重复起转 */
    assert(left > 0 && right > 0);
    for (int i = 0; i < 3; ++i) {
        if (i == 1) side = -side;
        hold(0x18, i == 0 ? 25 : 10);
        if (i != 0) frame(side < 0 ? 0x1f : 0xf8);
        if (i == 2) hold(0, 15);
        else hold(side < 0 ? 0x01 : 0x80, i == 0 ? EDGE_PROBE_MS + PERIOD_MS : PERIOD_MS);
        assert(left == side * REV_PWM && right == -left);
        hold(0x18, REV_MIN_EXIT_MS);
        check_counter(side, 0x18);
    }
}

static void check_corner_recovery(int side)
{
    int edge = side < 0 ? 0x01 : 0x80;
    int single = side < 0 ? 0x08 : 0x10;
    int inner = side < 0 ? 0x04 : 0x20;
    for (int initial = -1; initial <= 1; initial += 2) {
        start();
        hold(initial < 0 ? 0x01 : 0x80, EDGE_PROBE_MS + PERIOD_MS);
        hold(CENTER, REV_MIN_EXIT_MS);
        check_counter(initial, single);
        for (int i = 0; i < 12; ++i) {
            frame(i % 2 ? single : single ^ CENTER);
            assert(state.recovering && !state.rearm_run);
            assert(left == CENTER_PWM && right == left + RIGHT_TRIM_STRAIGHT);
        }
        frame(single);
        assert(left == CENTER_PWM && right == left + RIGHT_TRIM_STRAIGHT);
        frame(single);
        assert(left - right + RIGHT_TRIM_STRAIGHT == side * CENTER_STEP_PWM);
        hold(single, 25);           /* 单灯压线并不代表已经回正 */
        frame(inner);
        int turn = side * (left - right + RIGHT_TRIM_STRAIGHT);
        assert(turn > 0);
        for (int ms = 0; ms < 2 * REV_COOL_MS; ms += PERIOD_MS) {
            frame(edge);            /* 同侧欠转或反侧过冲，超过原冷却也不重复反转 */
            assert(!state.rev_side && !state.pending_side && left > 0 && right > 0);
            assert(side * (left - right + RIGHT_TRIM_STRAIGHT) > turn);
        }
        int l = left, r = right;
        hold(0, RECOVER_GAP_MS);
        assert(left == l && right == r);
        frame(inner);
        assert(side * (left - right + RIGHT_TRIM_STRAIGHT) == turn);
        hold(CENTER, 25);
        assert(left == CENTER_PWM && right == left + RIGHT_TRIM_STRAIGHT);
        hold(edge, EDGE_PROBE_MS + PERIOD_MS);
        assert(left == side * REV_PWM && right == -left);
    }

    hold(CENTER, REV_MIN_EXIT_MS);
    check_counter(side, single);
    hold(0, RECOVER_GAP_MS + PERIOD_MS);  /* 中线断路不能凭单灯猜方向 */
    assert(left > 0 && right > 0);
    frame(edge);
    hold(0, RECOVER_GAP_MS + PERIOD_MS);  /* 外沿后持续全灭仍能找线 */
    assert(left == side * REV_PWM && right == -left);
    hold(CENTER, REV_MIN_EXIT_MS);
    check_counter(side, edge);
    crossing();
    assert(state.cross_total == 1 && !state.recovering);

    start();
    hold(edge, EDGE_PROBE_MS + PERIOD_MS);
    hold(CENTER, REV_MIN_EXIT_MS);
    check_counter(side, single);
    hold(single, REV_COOL_MS);
    frame(side < 0 ? 0x0f : 0xf0); /* 没有双灯回中，仍允许明确的下一处宽直角 */
    frame(edge);
    assert(left == side * REV_PWM && right == -left);

    start();
    state.island_side = side;
    state.island_since = clock_ms; /* 尚未到下岛时间，岛内顶点仍直接起转 */
    frame(edge);
    hold(CENTER, REV_MIN_EXIT_MS);
    check_counter(side, single);
    hold(single, REV_COOL_MS);
    frame(edge);                   /* 岛内下一顶点可能只有单侧外沿 */
    assert(left == side * REV_PWM && right == -left);
}

static void check_corner(int side)
{
    int outer = side < 0 ? 0x01 : 0x80;
    int wide = side < 0 ? 0x1f : 0xf8;
    int inner = side < 0 ? 0x04 : 0x20;
    int exit_bit = side < 0 ? 0x10 : 0x08;

    start();
    crossing();
    crossing();
    /* 中线仍亮时从第一次看到外沿计时，持续亮也应在 35 ms 起转。 */
    hold(wide, REV_DELAY_MS);
    assert(!led1 && left > 0 && right > 0);
    frame(wide);
    assert(left == side * REV_PWM && right == -left);
    hold(exit_bit, REV_MIN_EXIT_MS + PERIOD_MS);
    assert(left == side * REV_PWM && right == -left); /* 探头还没灭过 */
    frame(inner);
    frame(exit_bit);
    check_counter(side, exit_bit);

    /* 不等八路全灭。中线消失当拍起转，即使外沿已移到 X3/X6。 */
    start();
    frame(wide);
    ok = 0;
    frame(0);
    assert(left > 0 && right > 0);
    ok = 1;
    frame(inner);
    assert(left == side * REV_PWM && right == -left);
    hold(exit_bit, REV_MIN_EXIT_MS - PERIOD_MS);
    assert(left == side * REV_PWM && right == -left);
    frame(0x18);
    check_counter(side, 0x18);
    assert(left == STRAIGHT_PWM + 180 && right == left + RIGHT_TRIM_STRAIGHT);

    /* 外沿先亮时留出十字判断时间；超时仍没找到线则正转直行。 */
    start();
    hold(outer, EDGE_PROBE_MS + PERIOD_MS);
    assert(left == side * REV_PWM && right == -left);
    hold(0, REV_MAX_MS);
    assert(left == STRAIGHT_PWM && right == STRAIGHT_PWM + RIGHT_TRIM_STRAIGHT);

    /* 枚举满足退出条件的窄线，验证反打结束后恢复正转。 */
    for (int m = 1; m <= 255; ++m) {
        if (!(m & exit_bit) || __builtin_popcount((unsigned)m) > 3) continue;
        start();
        hold(outer, EDGE_PROBE_MS + REV_MIN_EXIT_MS);
        frame(m);
        check_counter(side, 0x18);
    }
}

static void check_no_corner(void)
{
    start();
    frame(0);
    assert(left == STRAIGHT_PWM && right == STRAIGHT_PWM + RIGHT_TRIM_STRAIGHT);
    frame(0x19);
    hold(0x18, 50);             /* 外沿只是毛刺，持续回正后取消等待 */
    frame(0);
    assert(left > 0 && right > 0);
    frame(0x98);
    frame(0xff);
    frame(0);
    assert(left > 0 && right > 0);
    ok = 0;
    hold(0, I2C_FAIL_MS + PERIOD_MS);
    assert(!follow_running() && !left && !right);
}

/* 逐拍改变最外沿与中线同亮的时间差，覆盖两侧入口和两种出口方向。 */
static void check_junction_probe(int side)
{
    int edge = side < 0 ? 0x01 : 0x80;
    int near = side < 0 ? 0x02 : 0x40;
    int center = side < 0 ? 0x08 : 0x10;
    for (int mode = 0; mode < 3; ++mode) {
        for (int gap = 0; gap < JUNCTION_PROBE_MS + REV_MIN_EXIT_MS; gap += PERIOD_MS) {
            start();
            crossing();
            crossing();
            if (mode) {
                frame((mode == 1 ? edge : edge ^ OUTER) | CENTER);
                hold(CENTER, ISLAND_MIN_MS);
                assert(led1 && !state.junction_side);
            }
            int base = left, trimmed = right;
            hold(near | CENTER, 15);  /* 与中线有白色间隔的支线不能先拉偏车头 */
            assert(left == base && right == trimmed);
            for (int t = 0; t < gap; t += PERIOD_MS) {
                frame(edge);
                if (t < JUNCTION_PROBE_MS || mode == 2)
                    assert(left > 0 && right > 0 && !state.rev_side);
                else assert(state.rev_side == side);
            }
            frame(edge | center);    /* 仅一帧有效分支也不能漏掉 */
            int turn = mode ? -side : side;
            assert(led1 == !mode && state.junction_side == turn);
            assert(!state.rev_side && !state.pending_side && !state.counter_side);
            assert(left == turn * JUNCTION_PWM && right == -left);
            int credit = !mode && gap > JUNCTION_PROBE_MS ? gap - JUNCTION_PROBE_MS : 0;
            int duration = mode ? JUNCTION_OUT_MS : JUNCTION_IN_MS;
            hold(CENTER, duration - credit - PERIOD_MS);
            assert(left == turn * JUNCTION_PWM && right == -left);
            frame(CENTER);
            assert(left == (mode ? AFTER_STRAIGHT_PWM : AFTER_STRAIGHT_UP_PWM));
            assert(right == left + RIGHT_TRIM_STRAIGHT);
        }
    }

    start();
    crossing();
    crossing();
    frame(edge);
    hold(center, REV_DELAY_MS + PERIOD_MS);
    assert(!led1 && !state.rev_side && !state.pending_side);  /* 两帧不能拼成岛口 */
    frame(edge);
    frame(side < 0 ? 0x0f : 0xf0);
    frame(edge);
    assert(!led1 && state.rev_side == side);                /* 宽直角不等岛口 */
    frame(edge | CENTER);
    assert(!led1 && state.rev_side == side);

    start();
    crossing();
    crossing();
    hold(edge, JUNCTION_PROBE_MS + PERIOD_MS);
    frame(edge | 0x42 | CENTER);  /* 两侧都有信号，不能在反转中误判为岛口 */
    assert(!led1 && state.rev_side == side);
    hold(edge, REV_MIN_EXIT_MS);
    frame(edge | CENTER);        /* 已超过接管窗口，仍由普通直角负责回线 */
    assert(!led1 && !state.junction_side);

    start();
    crossing();
    crossing();
    frame(edge | CENTER);
    hold(CENTER, ISLAND_MIN_MS - 15);
    frame(edge);
    frame(edge | center);
    assert(led1 && !state.rev_side);
    frame(edge | center);
    assert(!led1 && state.junction_side == -side);   /* 恰好满两秒才准下岛 */
}

static void island(int side, int center, int exit_outer, int exit_center)
{
    int outer = side < 0 ? 0x01 : 0x80;
    int exit_rest = exit_outer == 0x01 ? 0x06 : 0x60;
    int exit_side = exit_outer == 0x01 ? 1 : -1;

    frame(outer | center);
    assert(led1 && left == side * JUNCTION_PWM && right == -left);
    hold(exit_outer | center, JUNCTION_IN_MS - PERIOD_MS);
    assert(left == side * JUNCTION_PWM && right == -left);
    frame(0);
    assert(left == AFTER_STRAIGHT_UP_PWM && right == left + RIGHT_TRIM_STRAIGHT);
    hold(0x18, AFTER_STRAIGHT_UP_MS - PERIOD_MS);
    assert(left == AFTER_STRAIGHT_UP_PWM && right == left + RIGHT_TRIM_STRAIGHT);
    frame(0x18);
    /* 强制直行结束后扫过反侧主线，不能转回去，也不能提前下岛。 */
    int opposite = outer ^ 0x81;
    frame(opposite | 0x18);
    assert(led1 && right == left + RIGHT_TRIM_STRAIGHT);
    frame(opposite);
    assert(led1 && left == STRAIGHT_PWM && right == STRAIGHT_PWM + RIGHT_TRIM_STRAIGHT);
    hold(opposite | 0x18, REV_DELAY_MS + PERIOD_MS);
    assert(led1 && left > 0 && right > 0);
    frame(0);
    assert(led1 && left == STRAIGHT_PWM && right == STRAIGHT_PWM + RIGHT_TRIM_STRAIGHT);
    hold(0x18, 50);
    frame(side < 0 ? 0x02 : 0x40); /* X2/X7 单亮仍可差速纠偏 */
    assert(left > 0 && right > 0 && left != right);
    frame(outer);
    assert(left == side * REV_PWM && right == -left);
    hold(0x18, REV_MIN_EXIT_MS);
    check_counter(side, 0x18);
    hold(0x18, ISLAND_MIN_MS);
    frame(0xff);
    assert(led1 && left > 0 && right > 0);
    frame(0x99);                 /* 两端同亮不能选边 */
    assert(led1 && left > 0 && right > 0);
    frame(0xda);                 /* 弱十字不能下岛 */
    assert(led1 && left > 0 && right > 0);
    frame(exit_outer);
    frame(exit_rest);
    assert(led1);
    assert(left > 0 && right > 0); /* 已可下岛，先等中线与外沿同时压黑 */
    if (exit_outer == outer) {
        hold(exit_rest, JUNCTION_PROBE_MS - PERIOD_MS);
        assert(left == side * REV_PWM && right == -left);
    }
    hold(0x18, REV_MIN_EXIT_MS + REV_COOL_MS);
    assert(led1 && left > 0 && right > 0);
    frame(exit_outer | exit_center);
    assert(!led1 && left == exit_side * JUNCTION_PWM && right == -left);
    hold((exit_outer ^ 0x81) | exit_center, JUNCTION_OUT_MS - PERIOD_MS);
    assert(left == exit_side * JUNCTION_PWM && right == -left);
    frame(0x18);
    assert(left == AFTER_STRAIGHT_PWM && right > 0);
    hold(0xff, 30);              /* 下岛强制直行期间不计终点十字 */
    assert(left == AFTER_STRAIGHT_PWM && right > 0);
    hold(0x18, AFTER_STRAIGHT_MS - 30);
}

static void check_first_arc(void)
{
    static const int sweep[] = {0x10, 0x30, 0x20, 0x60, 0x40, 0xc0, 0x80};
    start();
    crossing();
    crossing();
    island(1, 0x18, 0x01, 0x08);
    hold(0x18, 450);  /* 出岛保护已解除，旧版在右外沿会原地反转 */
    frame(0x30);
    assert(left - right + RIGHT_TRIM_STRAIGHT == ARC_BEND_STEP);
    hold(0x18, ARC_CENTER_MS + PERIOD_MS);
    assert(state.arc_phase == ARC_WAIT);

    for (unsigned i = 0; i < sizeof(sweep) / sizeof(sweep[0]); ++i) {
        for (int j = 0; j < 6; ++j) {
            frame(sweep[i]);
            assert(left > 0 && right > 0 && !state.rev_side && !state.counter_side);
        }
    }
    assert(left > right && state.arc_phase == ARC_FOLLOW);
    assert(left - right + RIGHT_TRIM_STRAIGHT == 2 * ARC_GAIN * 70);
    int l = left, r = right;
    hold(0, ARC_GAP_MS - PERIOD_MS);
    assert(left == l && right == r);
    hold(0x40, 30);
    hold(0x30, 30);
    assert(left - right + RIGHT_TRIM_STRAIGHT == ARC_BEND_MAX);
    frame(0x18);
    assert(left == ARC_PWM && right == left + RIGHT_TRIM_STRAIGHT);
    for (int t = 0; t < ARC_CENTER_MS; t += PERIOD_MS) {
        l = left;
        frame(0x18);
        assert(left >= l && right == left + RIGHT_TRIM_STRAIGHT);
    }
    assert(state.arc_phase == ARC_OFF && left == CENTER_PWM);
    hold(0x18, BOOST_AFTER_MS + 2 * PERIOD_MS);
    assert(left == CENTER_PWM + BOOST_DELTA);
    hold(0x80, JUNCTION_PROBE_MS);
    assert(left > 0 && right > 0);  /* 第二岛入口已经开放 */
    frame(0x80);
    assert(left == REV_PWM && right == -REV_PWM);
}

static void check_arc_interrupt(void)
{
    start();
    state.arc_phase = ARC_WAIT;
    frame(0x60);
    frame(0xf8);  /* 宽黑直角 */
    frame(0x80);
    assert(state.arc_phase == ARC_OFF && right == -REV_PWM);

    start();
    state.arc_phase = ARC_WAIT;
    frame(0xc0);
    crossing();
    assert(state.arc_phase == ARC_OFF && state.cross_total == 1);

    start();
    state.arc_phase = ARC_WAIT;
    frame(0x80);
    hold(0, ARC_GAP_MS + LOST_REV_MS);
    assert(state.arc_phase == ARC_OFF && right == -REV_PWM);

    start();
    state.arc_phase = ARC_WAIT;
    hold(0x60, ARC_MAX_MS + PERIOD_MS);
    assert(state.arc_phase == ARC_OFF);
}

int main(void)
{
    check_junction_probe(-1);
    check_junction_probe(1);
    check_first_arc();
    check_arc_interrupt();
    check_straight(0);
    check_straight(1);
    check_bend(-1);
    check_bend(1);
    check_cross_confirmation();
    check_counter_interrupt();
    check_no_corner();
    check_lost_turn(-1);
    check_lost_turn(1);
    check_successive_corners(-1);
    check_successive_corners(1);
    check_corner_recovery(-1);
    check_corner_recovery(1);
    check_corner_after_cross(-1);
    check_corner_after_cross(1);
    check_corner(-1);
    check_corner(1);
    start();
    crossing();
    crossing();
    frame(0x90);                 /* X8 + X5，只有一路中线也能上岛 */
    assert(led1 && left > 0 && right < 0);
    hold(0x90, JUNCTION_IN_MS - PERIOD_MS);
    ok = 0;
    frame(0);                    /* 读失败不能延长定时上岛反转 */
    assert(left > 0 && right > 0);
    start();
    crossing();
    assert(!led2);
    frame(0x98);
    assert(!led1 && left > 0 && right > 0);
    crossing();
    assert(led2);
    frame(0x99);                 /* 两端同亮不猜方向 */
    assert(!led1 && left > 0 && right > 0);
    frame(0xda);                 /* X2 + X7，十字优先 */
    assert(!led1 && left > 0 && right > 0);
    hold(0x18, 60);
    island(1, 0x18, 0x01, 0x08);
    hold(0x18, ISLAND_COOL_MS);
    crossing();                  /* 两岛之间的十字不能计入终点 */
    island(-1, 0x08, 0x80, 0x10);
    assert(state.arc_phase == ARC_OFF); /* 第二次下岛不启用圆弧保护 */
    crossing();                  /* 刚结束强制直行，仍在出岛冷却期 */
    assert(follow_running() && state.crosses == 1);
    hold(0x18, ISLAND_COOL_MS);
    frame(0x98);                 /* 不再识别第三个岛 */
    assert(!led1);
    hold(0x18, 60);
    hold(0xff, 150);             /* 持续压在同一十字上只记一次 */
    assert(follow_running() && state.crosses == 2);
    hold(0x18, 60);
    hold(0x42, 50);             /* 弱十字不得触发终点停车 */
    assert(follow_running() && state.crosses == 2);
    hold(0x18, 60);
    frame(0xff);
    assert(follow_running() && left > 0 && right > 0);
    frame(0xff);                 /* 第三个十字确认当拍必须停车 */
    assert(!follow_running() && follow_finished() && follow_lap_ms() > 0);
    assert(!left && !right);
    /* 出口方向由本帧外沿决定，不能沿用入口方向。 */
    start();
    crossing();
    crossing();
    island(1, 0x18, 0x80, 0x18);
    hold(0x18, ISLAND_COOL_MS);
    island(-1, 0x18, 0x01, 0x18);
    puts("follow_test: OK");
    return 0;
}
