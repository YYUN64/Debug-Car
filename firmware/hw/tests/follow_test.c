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

static void check_corner(int side)
{
    int outer = side < 0 ? 0x01 : 0x80;
    int wide = side < 0 ? 0x1f : 0xf8;
    int inner = side < 0 ? 0x04 : 0x20;
    int exit_bit = side < 0 ? 0x10 : 0x08;

    start();
    crossing();
    crossing();
    hold(wide, 60);
    assert(!led1 && left > 0 && right > 0);
    hold(outer, 80);
    assert(left > 0 && right > 0);
    hold(inner, 50);
    assert(left > 0 && right > 0);
    ok = 0;
    frame(0);                    /* 读失败不算全灭 */
    assert(left > 0 && right > 0);
    ok = 1;
    frame(0);
    assert(left == side * REV_PWM && right == -left);
    frame(exit_bit);
    assert(left == side * REV_PWM && right == -left);
    hold(exit_bit, REV_MIN_EXIT_MS);
    assert(left > 0 && right > 0);
}

static void check_dark_only(void)
{
    /* 没过两个十字时，即使上一拍已经看到外沿，任何非零掩码都不能起转。 */
    for (int m = 1; m <= 255; ++m) {
        start();
        frame(0x80);
        frame(m);
        assert(left >= 0 && right >= 0);
    }
    start();
    frame(0);
    assert(left > 0 && right > 0);
    frame(0x01);
    hold(0x18, 50);
    frame(0);
    assert(left > 0 && right > 0);
    frame(0x80);
    hold(0x20, LOST_SIDE_MS + PERIOD_MS);
    frame(0);
    assert(left > 0 && right > 0);
    frame(0x01);
    hold(0, REV_MAX_MS + PERIOD_MS);
    assert(left > 0 && right > 0);
    ok = 0;
    hold(0, I2C_FAIL_MS + PERIOD_MS);
    assert(!follow_running() && !left && !right);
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
    assert(left == AFTER_STRAIGHT_UP_PWM && right > 0);
    hold(0x18, AFTER_STRAIGHT_UP_MS);
    frame(exit_outer | exit_center); /* 岛内不足两秒，不能提前下岛 */
    assert(led1 && left > 0 && right > 0);
    hold(0x18, 50);
    frame(side < 0 ? 0x02 : 0x40); /* X2/X7 单亮仍可差速纠偏 */
    assert(left > 0 && right > 0 && left != right);
    hold(outer, 50);
    assert(left > 0 && right > 0);
    frame(0);
    assert(left == side * REV_PWM && right == -left);
    hold(0x18, ISLAND_MIN_MS);
    frame(0xff);
    assert(led1 && left > 0 && right > 0);
    frame(0x99);                 /* 两端同亮不能选边 */
    assert(led1 && left > 0 && right > 0);
    frame(0xda);                 /* 弱十字不能下岛 */
    assert(led1 && left > 0 && right > 0);
    frame(exit_outer);
    frame(exit_rest);
    assert(led1 && left > 0 && right > 0); /* 旧出口序列不能触发 */
    frame(exit_outer | exit_center);
    assert(!led1 && left == exit_side * JUNCTION_PWM && right == -left);
    hold((exit_outer ^ 0x81) | exit_center, JUNCTION_OUT_MS - PERIOD_MS);
    assert(left == exit_side * JUNCTION_PWM && right == -left);
    frame(0x18);
    assert(left == AFTER_STRAIGHT_PWM && right > 0);
    hold(0x18, ISLAND_COOL_MS);
}

int main(void)
{
    check_dark_only();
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
    island(-1, 0x08, 0x80, 0x10);
    for (int i = 1; i < CROSS_STOP_COUNT; ++i) crossing();
    assert(follow_running());
    crossing();
    assert(!follow_running() && follow_finished() && follow_lap_ms() > 0);
    assert(!left && !right);
    /* 出口方向由本帧外沿决定，不能沿用入口方向。 */
    start();
    crossing();
    crossing();
    island(1, 0x18, 0x80, 0x18);
    island(-1, 0x18, 0x01, 0x18);
    puts("follow_test: OK");
}
