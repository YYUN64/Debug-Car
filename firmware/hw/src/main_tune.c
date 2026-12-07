/**
  ******************************************************************************
  * @file    main_tune.c
  * @brief   调参固件入口（和菜单固件分开编译，互不影响）
  *
  *   make tune        -> tune_fw.bin
  *   make tune_flash  -> 烧到 0x08000000
  *
  * 这版没有菜单、没有 OLED：上电就等串口的 SET 指令，
  * 收到就按 50ms 节拍跑轮速 PID 并回 CSV。
  * 台架实验：车轮悬空、电机线接好、USB 转串口插上。
  ******************************************************************************
  */

#include "hw.h"
#include "usart.h"
#include "motor.h"
#include "encoder.h"
#include "tune.h"

int main(void) {
	hw_init();       /* 时钟 / 引脚 / SysTick 1ms */
	uart_init();     /* USART1 115200，PA9=TX / PA10=RX */
	motor_init();    /* TB6612 + TIM1 */
	encoder_init();  /* 左右编码器 */
	tune_init();

	uart_puts("# tune fw ready (wait SET)\r\n");

	for (;;) {
		encoder_update();   /* 编得越勤越准 */
		tune_tick();        /* 内部 50ms 节拍：PID + CSV + 收指令 */
	}

	return 0;
}
