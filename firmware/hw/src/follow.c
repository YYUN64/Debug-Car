/**
  ******************************************************************************
  * @file    follow.c
  * @brief   五路灰度循迹：位置式 PD + 差速
  *
  * 速度整定（PWM 周期 999）：
  *   基础速度 260（约 26%），转向量最大 ±300，输出夹在 0~600 之间
  *   参数偏保守，先让车能跟住线；要提速改 TRACK_BASE_SPEED 和 Kp/Kd
  *
  * 安全：丢线超过 300ms 自动停车；启动后必须先看到线才会动。
  ******************************************************************************
  */

#include "follow.h"
#include "motor.h"
#include "track.h"

#define TRACK_BASE_SPEED   260
#define TRACK_KP           8
#define TRACK_KD           8
#define TRACK_STEER_MAX    300
#define TRACK_SPEED_MAX    600
#define TRACK_LOST_STOP_MS 300

static int running = 0;
static int last_pos = 0;
static int lost_ms = 0;

void follow_start(void) {
	running = 1;
	last_pos = 0;
	lost_ms = 0;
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
	int left;
	int right;

	if (running == 0) {
		return;
	}

	pos = track_position();

	if (pos == 99) {                       /* 丢线 */
		lost_ms += ms;
		if (lost_ms >= TRACK_LOST_STOP_MS) {
			follow_stop();                 /* 别冲出去，直接停 */
		}
		return;
	}

	lost_ms = 0;

	steer = pos * TRACK_KP + (pos - last_pos) * TRACK_KD;
	last_pos = pos;

	if (steer > TRACK_STEER_MAX)  steer = TRACK_STEER_MAX;
	if (steer < -TRACK_STEER_MAX) steer = -TRACK_STEER_MAX;

	/* 线偏右（pos > 0）→ 左轮快、右轮慢，车头往右转 */
	left  = TRACK_BASE_SPEED + steer;
	right = TRACK_BASE_SPEED - steer;

	if (left > TRACK_SPEED_MAX)   left = TRACK_SPEED_MAX;
	if (left < 0)                 left = 0;
	if (right > TRACK_SPEED_MAX)  right = TRACK_SPEED_MAX;
	if (right < 0)                right = 0;

	motor_set(left, right);
}
