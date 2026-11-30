/**
  ******************************************************************************
  * @file    track.h
  * @brief   五路灰度（数字量，黑线为高）
  *
  *   PA4 = 最左   PA5 = 中左   PA12 = 中   PB0 = 中右   PB1 = 最右
  ******************************************************************************
  */

#ifndef TRACK_H
#define TRACK_H

void track_init(void);

/* bit0 = 最左 … bit4 = 最右；1 表示这一路压在黑线上 */
int track_mask(void);

/* 线的位置：-20（偏左）~ +20（偏右），0 = 正中；99 = 一路都没看到（丢线） */
int track_position(void);

/* 有几路压线 */
int track_count(void);

#endif /* TRACK_H */
