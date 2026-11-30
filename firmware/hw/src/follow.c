/**
  ******************************************************************************
  * @file    follow.c
  * @brief   五路灰度循迹：位置 PD + 转弯降速 + 斜率限制
  *
  * 赛道（2026-11-30 的图纸）：2400 × 3200 mm，线宽 18 mm，最小弯 R300，
  * 有 120°/135° 转角和 180° 掉头。所以：
  *   - 直道不用很快，弯道必须能压住；
  *   - 偏得越多，基础速度越低（进弯自动减速）；
  *   - 输出做斜率限制，避免一帧跳到底把车甩出去；
  *   - 丢线 150ms 直接停，不再“闭着眼”继续冲。
  ******************************************************************************
  */

#include "follow.h"
#include "motor.h"
#include "track.h"

#define TRACK_BASE_SPEED   200     /* 直道基础速度（PWM 满量程 999） */
#define TRACK_MIN_SPEED    120     /* 满舵时的基础速度 */
#define TRACK_KP           5       /* 位置项：pos 每 1 单位给 5 的差速 */
#define TRACK_KD           2       /* 微分项：抑制左右摆 */
#define TRACK_DEADBAND     5       /* |pos| 小于这个值当正中，不转向 */
#define TRACK_STEER_MAX    220     /* 差速上限 */
#define TRACK_SPEED_MAX    420     /* 单轮上限，别超过 420（约 42%） */
#define TRACK_SLEW_STEP    40      /* 每 5ms 最多变化 40，防止突变 */
#define TRACK_LOST_STOP_MS 150

static int running = 0;
static int last_pos = 0;
static int lost_ms = 0;
static int last_left = 0;
static int last_right = 0;

static int slew(int now, int target, int step) {
	if (target > now + step) return now + step;
	if (target < now - step) return now - step;
	return target;
}

void follow_start(void) {
	running = 1;
	last_pos = 0;
	lost_ms = 0;
	last_left = 0;
	last_right = 0;
	motor_stop();
}

void follow_stop(void) {
	running = 0;
	motor_stop();
}

int follow_running(void) {
	return running;
}

void follow_tick(int ms) {
	int pos;
	int steer;
	int base;
	int speed;
	int left;
	int right;

	if (running == 0) {
		return;
	}

	pos = track_position();

	if (pos == 99) {                        /* 丢线 */
		lost_ms += ms;
		if (lost_ms >= TRACK_LOST_STOP_MS) {
			follow_stop();
		}
		return;
	}

	lost_ms = 0;

	/* 正中附近不折腾 */
	if (pos > -TRACK_DEADBAND && pos < TRACK_DEADBAND) {
		pos = 0;
	}

	steer = pos * TRACK_KP + (pos - last_pos) * TRACK_KD;
	last_pos = pos;

	if (steer > TRACK_STEER_MAX)  steer = TRACK_STEER_MAX;
	if (steer < -TRACK_STEER_MAX) steer = -TRACK_STEER_MAX;

	/* 偏得越多，基础速度越低：200 → 120 */
	speed = pos;
	if (speed < 0) speed = -speed;
	base = TRACK_BASE_SPEED - speed * 2;
	if (base < TRACK_MIN_SPEED) base = TRACK_MIN_SPEED;

	/* 线偏右（pos > 0）→ 左轮快、右轮慢，车头往右转 */
	left  = base + steer;
	right = base - steer;

	if (left > TRACK_SPEED_MAX)  left = TRACK_SPEED_MAX;
	if (left < 0)                left = 0;
	if (right > TRACK_SPEED_MAX) right = TRACK_SPEED_MAX;
	if (right < 0)               right = 0;

	/* 每 5ms 最多变 40：起步不弹、转向不甩 */
	left  = slew(last_left, left, TRACK_SLEW_STEP);
	right = slew(last_right, right, TRACK_SLEW_STEP);
	last_left = left;
	last_right = right;

	motor_set(left, right);
}
