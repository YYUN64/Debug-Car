/**
  ******************************************************************************
  * @file    encoder.h
  * @brief   左右轮霍尔编码器（A/B 两相，轮询解码）
  *
  *  左轮：A = PA6，B = PA7
  *  右轮：A = PB7，B = PB6
  *
  * 用法：主循环里尽量勤地调 encoder_update()（每圈一次，别只在 5ms 里调），
  *       然后用 encoder_left() / encoder_right() 读累计计数（带方向，左右轮极性相反）。
  ******************************************************************************
  */

#ifndef ENCODER_H
#define ENCODER_H

void encoder_init(void);
void encoder_update(void);     /* 轮询解码，主循环每次调用 */
int  encoder_left(void);       /* 左轮累计计数，前进为正 */
int  encoder_right(void);      /* 右轮累计计数，前进为负 */
void encoder_reset(void);      /* 清零 */

#endif /* ENCODER_H */
