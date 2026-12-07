/**
  ******************************************************************************
  * @file    speed.c
  * @brief   轮速 PID（整数定点，增益放大 1000 倍）
  *
  * 公式（每 50ms 算一次）：
  *   e      = sp - meas
  *   integ += e                       // 限幅 ±100000，防积分饱和
  *   deriv  = e - prev_e
  *   pwm    = (kp*e + ki*integ + kd*deriv) / 1000
  * 输出再限幅 0..860，并做斜率限制（每 50ms 最多变 80）。
  *
  * 为什么全用 int：
  *   8MHz、没有 FPU、没有 libc。整数乘加一次几十个周期，50ms 里绰绰有余；
  *   浮点要软实现，还会把代码撑大。工具只认数值，不关心是不是定点。
  ******************************************************************************
  */

#include "speed.h"

#define PWM_MAX        860
#define PWM_STEP       80      /* 每 50ms 最大变化量 */
#define INTEG_LIMIT    100000  /* 积分限幅 */

static struct {
	int kp, ki, kd;      /* 放大 1000 倍 */
	long integ;
	int prev_e;
	int out;
	int started;
} sp_state;

void speed_reset(void) {
	sp_state.integ = 0;
	sp_state.prev_e = 0;
	sp_state.out = 0;
	sp_state.started = 0;
}

void speed_set_gains(int kp_m, int ki_m, int kd_m) {
	/* 护栏：即使上位机发疯，也不会把参数写进离谱的范围 */
	if (kp_m < 0) kp_m = 0;
	if (ki_m < 0) ki_m = 0;
	if (kd_m < 0) kd_m = 0;
	if (kp_m > 100000) kp_m = 100000;   /* P <= 100 */
	if (ki_m > 50000)  ki_m = 50000;    /* I <= 50  */
	if (kd_m > 50000)  kd_m = 50000;    /* D <= 50  */

	sp_state.kp = kp_m;
	sp_state.ki = ki_m;
	sp_state.kd = kd_m;

	/* 参数一变就清积分和上一次误差：和 firmware.cpp 的约定一致，
	 * 否则新参数下积分项会带着旧值冲一下。 */
	sp_state.integ = 0;
	sp_state.prev_e = 0;
}

void speed_get_gains(int *kp_m, int *ki_m, int *kd_m) {
	*kp_m = sp_state.kp;
	*ki_m = sp_state.ki;
	*kd_m = sp_state.kd;
}

int speed_pid(int sp, int meas) {
	int e;
	int deriv;
	long acc;
	int want;

	if (!sp_state.started) {
		sp_state.started = 1;
		sp_state.prev_e = sp - meas;
	}

	e = sp - meas;
	sp_state.integ += e;
	if (sp_state.integ > INTEG_LIMIT)  sp_state.integ = INTEG_LIMIT;
	if (sp_state.integ < -INTEG_LIMIT) sp_state.integ = -INTEG_LIMIT;

	deriv = e - sp_state.prev_e;
	sp_state.prev_e = e;

	/* 先算成“毫增益 × 误差”的长整型，再除 1000 */
	acc = (long)sp_state.kp * e
	    + (long)sp_state.ki * sp_state.integ
	    + (long)sp_state.kd * deriv;
	want = (int)(acc / 1000);

	if (want > PWM_MAX) want = PWM_MAX;
	if (want < 0) want = 0;

	/* 斜率限制：别一上来就满占空比 */
	if (want > sp_state.out + PWM_STEP) want = sp_state.out + PWM_STEP;
	if (want < sp_state.out - PWM_STEP) want = sp_state.out - PWM_STEP;

	sp_state.out = want;
	return sp_state.out;
}
