#include "hw.h"
#include "regs.h"

static volatile uint32_t start_ms = 0;
void SysTick_Handler(void) { start_ms++ ; } // 负责计时从开机到现在的时间
// "& 与"  "| 或"  "~ 非"
void hw_init (void) {
	// 开 GPIOA、GPIOB、GPIOC 的时钟（方案 C：跑在朋友的车上）
	RCC->APB2ENR |= RCC_APB2ENR_IOPAEN | RCC_APB2ENR_IOPBEN | RCC_APB2ENR_IOPCEN;

	/* ---- LED ---- */
	// LED1 = PC13（板载，低电平亮）：推挽输出，先输出高 = 灭
	GPIOC->BSRR = (1U << 13);
	GPIOC->CRH  = (GPIOC->CRH & ~(0xFU << 20)) | (0x2U << 20);

	// LED2 = PB5（外接，高电平亮）：推挽输出，先输出低 = 灭
	GPIOB->BRR  = (1U << 5);
	GPIOB->CRL  = (GPIOB->CRL & ~(0xFU << 20)) | (0x2U << 20);

	/* ---- 按键：上拉输入，按下读到 0 ---- */
	// 键1 = PA0（他板上的 NEXT 键）
	GPIOA->CRL  = (GPIOA->CRL & ~0xFU) | 0x8U;
	GPIOA->ODR |= (1U << 0);
	// 键2 = PA1（他板上的 CONFIRM 键）
	GPIOA->CRL  = (GPIOA->CRL & ~(0xFU << 4)) | (0x8U << 4);
	GPIOA->ODR |= (1U << 1);
	// 只有两个键：PA0（NEXT）、PA1（CONFIRM）；键 3/4 用长按/短按模拟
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
	if (on == 1) { // PC13（板载，低电平亮）
		GPIOC->BRR  = (1U << 13);
	}
	else {
		GPIOC->BSRR = (1U << 13);
	}
}

void led2_set(int on) {
	if (on == 1) { // PB5（外接，高电平亮）
		GPIOB->BSRR = (1U << 5);
	}
	else {
		GPIOB->BRR  = (1U << 5);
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
static int a_stable = 0;
static int b_stable = 0;
static int a_cnt = 0;
static int b_cnt = 0;
static int b_hold = 0;

int keys_scan(void) {
	int a_raw = ((GPIOA->IDR & (1U << 0)) == 0U) ? 1 : 0;   /* PA0 按下为 1 */
	int b_raw = ((GPIOA->IDR & (1U << 1)) == 0U) ? 1 : 0;   /* PA1 按下为 1 */
	int ev = 0;

	/* PA0：消抖，按下沿立刻报“下移” */
	if (a_raw != a_stable) {
		a_cnt++;
		if (a_cnt >= 3) {
			a_cnt = 0;
			a_stable = a_raw;
			if (a_stable == 1) {
				ev = 2;
			}
		}
	}
	else {
		a_cnt = 0;
	}

	/* PA1：消抖，松开时按“按住多久”区分进入 / 返回 */
	if (b_raw != b_stable) {
		b_cnt++;
		if (b_cnt >= 3) {
			b_cnt = 0;
			b_stable = b_raw;
			if (b_stable == 1) {
				b_hold = 0;
			}
			else {
				ev = (b_hold >= 140) ? 4 : 3;   /* 140 × 5ms = 700ms */
			}
		}
	}
	else {
		b_cnt = 0;
	}

	if (b_stable == 1) {
		if (b_hold < 10000) {
			b_hold++;                            /* 5ms 一次，用来判长按 */
		}
	}

	return ev;
}
