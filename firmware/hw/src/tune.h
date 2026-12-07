/**
  ******************************************************************************
  * @file    tune.h
  * @brief   台架调参入口：50ms 上报 CSV + 收上位机指令 + 跑轮速 PID
  *
  * 协议和 llm-pid-tuner 的 generic_serial_csv 一致：
  *   下发：SET P:2.0 I:0.1 D:0.05 / SETPOINT:120 / RESET / STOP / STATUS
  *   上报：timestamp_ms,setpoint,input,pwm,error,p,i,d
  *
  * 安全：
  *   收到第一条 SET 才“上膛”输出 PWM；60s 没有新指令自动停车；
  *   任何按键按下立刻停车。台架上务必把车轮悬空。
  ******************************************************************************
  */

#ifndef TUNE_H
#define TUNE_H

void tune_init(void);
void tune_tick(void);    /* 主循环里一直调，内部自己按 50ms 节拍 */

#endif /* TUNE_H */
