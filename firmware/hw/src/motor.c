/**
  ******************************************************************************
  * @file    motor.c
  * @brief   TB6612 + TIM1 PWM（按 stm32.md 的接线）
  *
  *   左电机：IN1 = PB14、IN2 = PB15，PWM = PA8  (TIM1_CH1)
  *   右电机：IN1 = PB13、IN2 = PB12，PWM = PA11 (TIM1_CH4)
  *
  * 主频 8MHz（HSI，没开 PLL）：PSC = 7 → 计数 1MHz；ARR = 999 → PWM 1kHz。
  * 方向真值表（TB6612）：IN1=1 IN2=0 正转；IN1=0 IN2=1 反转；都 0 停止。
  ******************************************************************************
  */

#include "motor.h"
#include "regs.h"

#define MOTOR_DEADBAND  40      /* 低于这个占空比电机不转，防止嗡嗡响 */

/* 方向微调：哪一侧往后跑，就把对应的改成 1（等价于把 IN1/IN2 对调，不用改接线） */
#define MOTOR_SWAP_L    0
#define MOTOR_SWAP_R    0

/*
 * 2026-11-30 实测：按 TB6612 常规接法，车往后跑 → 说明方向脚实际接反了。
 * 这里把 IN1/IN2 对调（左：IN1=PB15 / IN2=PB14，右：IN1=PB12 / IN2=PB13），
 * 这样 motor_set(正数, 正数) 就是前进，接线一根不用动。
 * 如果以后换车，只需要改这两个函数里的引脚。
 */
static void left_dir(int in1, int in2) {
#if MOTOR_SWAP_L
	int t = in1; in1 = in2; in2 = t;
#endif
	if (in1) GPIOB->BSRR = (1U << 15); else GPIOB->BRR = (1U << 15);
	if (in2) GPIOB->BSRR = (1U << 14); else GPIOB->BRR = (1U << 14);
}

static void right_dir(int in1, int in2) {
#if MOTOR_SWAP_R
	int t = in1; in1 = in2; in2 = t;
#endif
	if (in1) GPIOB->BSRR = (1U << 12); else GPIOB->BRR = (1U << 12);
	if (in2) GPIOB->BSRR = (1U << 13); else GPIOB->BRR = (1U << 13);
}

void motor_init(void) {
	RCC->APB2ENR |= RCC_APB2ENR_IOPAEN | RCC_APB2ENR_IOPBEN | RCC_APB2ENR_TIM1EN;

	/* PA8 / PA11：复用推挽 50MHz（0xB） */
	GPIOA->CRH = (GPIOA->CRH & ~(0xFU << 0))  | (0xBU << 0);
	GPIOA->CRH = (GPIOA->CRH & ~(0xFU << 12)) | (0xBU << 12);

	/* PB12~PB15：推挽输出 2MHz（0x2） */
	GPIOB->CRH = (GPIOB->CRH & ~(0xFU << 16)) | (0x2U << 16);
	GPIOB->CRH = (GPIOB->CRH & ~(0xFU << 20)) | (0x2U << 20);
	GPIOB->CRH = (GPIOB->CRH & ~(0xFU << 24)) | (0x2U << 24);
	GPIOB->CRH = (GPIOB->CRH & ~(0xFU << 28)) | (0x2U << 28);
	GPIOB->BRR = (1U << 12) | (1U << 13) | (1U << 14) | (1U << 15);

	/* TIM1：1kHz PWM，CH1 / CH4 */
	TIM1->PSC   = 7U;
	TIM1->ARR   = 999U;
	TIM1->CCMR1 = TIM_CCMR1_OC1M_PWM1 | TIM_CCMR1_OC1PE;
	TIM1->CCMR2 = TIM_CCMR2_OC4M_PWM1 | TIM_CCMR2_OC4PE;
	TIM1->CCER  = TIM_CCER_CC1E | TIM_CCER_CC4E;
	TIM1->BDTR  = TIM_BDTR_MOE;          /* 高级定时器必须开 MOE 才有输出 */
	TIM1->CR1   = TIM_CR1_CEN;
	TIM1->EGR   = TIM_EGR_UG;
	TIM1->CCR1  = 0;
	TIM1->CCR4  = 0;
}

/* 1 = 轮子停转时用"短接刹车"（IN1=IN2=1），0 = 滑行（IN1=IN2=0）。
 * 转弯时内轮给 0，滑行会被地面拖着转，半径变大；短接才真的拖住。
 */
static int brake_mode = 0;

void motor_set_brake(int on) {
	brake_mode = (on != 0) ? 1 : 0;
}

void motor_set(int left, int right) {
	int s;

	/* ---- 左轮 ---- */
	s = left;
	if (s > 1000) s = 1000;
	if (s < -1000) s = -1000;
	if (s >= 0) {
		if (s < MOTOR_DEADBAND) {
			if (brake_mode) left_dir(1, 1); else left_dir(0, 0);
			s = 0;
		}
		else left_dir(1, 0);
	}
	else {
		s = -s;
		if (s < MOTOR_DEADBAND) {
			if (brake_mode) left_dir(1, 1); else left_dir(0, 0);
			s = 0;
		}
		else left_dir(0, 1);
	}
	TIM1->CCR1 = (uint32_t)s;

	/* ---- 右轮 ---- */
	s = right;
	if (s > 1000) s = 1000;
	if (s < -1000) s = -1000;
	if (s >= 0) {
		if (s < MOTOR_DEADBAND) {
			if (brake_mode) right_dir(1, 1); else right_dir(0, 0);
			s = 0;
		}
		else right_dir(1, 0);
	}
	else {
		s = -s;
		if (s < MOTOR_DEADBAND) {
			if (brake_mode) right_dir(1, 1); else right_dir(0, 0);
			s = 0;
		}
		else right_dir(0, 1);
	}
	TIM1->CCR4 = (uint32_t)s;
}

void motor_stop(void) {
	left_dir(0, 0);
	right_dir(0, 0);
	TIM1->CCR1 = 0;
	TIM1->CCR4 = 0;
}
