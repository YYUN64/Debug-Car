#include "hw.h"
#include "regs.h"

static volatile uint32_t start_ms = 0;
void SysTick_Handler(void) { start_ms++ ; } // 负责计时从开机到现在的时间
// "& 与"  "| 或"  "~ 非"
void hw_init (void) {
	// 开 GPIOA、GPIOB、GPIOC 的时钟（GPIOC 目前没有外设用，留着无害）
	RCC->APB2ENR |= RCC_APB2ENR_IOPAEN | RCC_APB2ENR_IOPBEN | RCC_APB2ENR_IOPCEN;

	/* ---- LED：本人板，PA5 = LED1、PA4 = LED2，高电平亮 ---- */
	GPIOA->BRR  = (1U << 5) | (1U << 4);
	GPIOA->CRL  = (GPIOA->CRL & ~(0xFU << 20)) | (0x2U << 20);   /* PA5 */
	GPIOA->CRL  = (GPIOA->CRL & ~(0xFU << 16)) | (0x2U << 16);   /* PA4 */

	/* ---- 按键：4 个，上拉输入，按下读到 0 ---- */
	// 键1 = PB1（上移）、键2 = PB0（下移）
	GPIOB->CRL  = (GPIOB->CRL & ~(0xFU << 4)) | (0x8U << 4);
	GPIOB->CRL  = (GPIOB->CRL & ~0xFU) | 0x8U;
	GPIOB->ODR |= (1U << 1) | (1U << 0);
	// 键3 = PA7（进入/执行）、键4 = PA6（返回）
	GPIOA->CRL  = (GPIOA->CRL & ~(0xFU << 28)) | (0x8U << 28);
	GPIOA->CRL  = (GPIOA->CRL & ~(0xFU << 24)) | (0x8U << 24);
	GPIOA->ODR |= (1U << 7) | (1U << 6);
	// ------
	SYSTICK->LOAD = 8000U - 1U;    // 8MHz ÷ 8000 = 1ms
	SYSTICK->VAL  = 0;             // 计数器清零
	// 使能 | 中断 | 内核时钟(8MHz)
	// bit0 | bit1 | bit2
	//  1   +  2   +  4  = 7U
	SYSTICK->CTRL = 7U;
	// SYSTICK->CTRL |= SYSTICK_CTRL_CLKSOURCE; // bit2：用 8MHz 内核时钟
	// SYSTICK->CTRL |= SYSTICK_CTRL_TICKINT;   // bit1：数到 0 进中断 
	// SYSTICK->CTRL |= SYSTICK_CTRL_ENABLE;    // bit0：开始计数,放最后
	// SYSTICK->CTRL = ENABLE | TICKINT | CLKSOURCE; // bit0 bit1 bit2
	// 用 |= 而不是 =：每一行只负责一个位，防止把上一行刚设的位冲掉
	// regs.h 定义了上面三个宏的值分别为4 2 1
}
// 输出模式下由BRR、BSRR决定电平
// 输入模式下由ODR决定电平

void led1_set(int on) {
	if (on == 1) { // PA5（外接，高电平亮）
		GPIOA->BSRR = (1U << 5);
	}
	else {
		GPIOA->BRR  = (1U << 5);
	}
}

void led2_set(int on) {
	if (on == 1) { // PA4（外接，高电平亮）
		GPIOA->BSRR = (1U << 4);
	}
	else {
		GPIOA->BRR  = (1U << 4);
	}
}

int key1_pressed(void) {
	if ((GPIOA->IDR & (1U << 0)) == 0) return 1;
	else return 0;
}

uint32_t millis(void) { return start_ms; } // 负责读取开机了多久

void delay_ms(uint32_t ms) { // 负责等待差值
    uint32_t start = start_ms;
    while ((start_ms - start) < ms) { }
}

// 'SysTick_Handler'  'millis'  'delay_ms' 三个函数组成一个完整的时钟

// 消抖 + 两键映射
/*
 * 朋友车上只有两个按键：PA0 = NEXT、PA1 = CONFIRM。
 * 菜单需要四个动作，这里把两个键映射成：
 *   PA0 按下          -> 2（下移）
 *   PA1 短按（松开）  -> 3（进入 / 执行）
 *   PA1 长按 ≥700ms   -> 4（返回）
 * “1（上移）”没有键，光标只会往下绕圈，能用就行。
 */
static int k_stable[4] = {0, 0, 0, 0};   /* 四个键的稳定状态 */
static int k_cnt[4]    = {0, 0, 0, 0};   /* 消抖计数 */

int keys_scan(void) {
	/* 四个键，按下为低：PB1=1 上移、PB0=2 下移、PA7=3 进入、PA6=4 返回 */
	int raw[4];
	int i;
	int ev = 0;

	raw[0] = ((GPIOB->IDR & (1U << 1)) == 0U) ? 1 : 0;
	raw[1] = ((GPIOB->IDR & (1U << 0)) == 0U) ? 1 : 0;
	raw[2] = ((GPIOA->IDR & (1U << 7)) == 0U) ? 1 : 0;
	raw[3] = ((GPIOA->IDR & (1U << 6)) == 0U) ? 1 : 0;

	for (i = 0; i < 4; i++) {
		if (raw[i] != k_stable[i]) {
			k_cnt[i]++;
			if (k_cnt[i] >= 3) {
				k_cnt[i] = 0;
				k_stable[i] = raw[i];
				if (k_stable[i] == 1 && ev == 0) {
					ev = i + 1;      /* 只报一次按下沿 */
				}
			}
		}
		else {
			k_cnt[i] = 0;
		}
	}

	return ev;
}
