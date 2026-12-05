/**
  ******************************************************************************
  * @file    track.h
  * @brief   八路灰度（I2C 模块，地址 0x12，寄存器 0x30）
  *
  * 模块返回 1 字节：bit7 = X1（最左） … bit0 = X8（最右）。
  * 这里统一转成：bit0 = 最左 … bit7 = 最右，1 = 压在黑线上。
  ******************************************************************************
  */

#ifndef TRACK_H
#define TRACK_H

void track_init(void);

/* 进入/退出校准：1 = 进入（把车在线上来回推一遍），0 = 退出并保存 */
void track_calibrate(int mode);

/* bit0 = 最左 … bit7 = 最右；1 表示这一路压在黑线上 */
int track_mask(void);

/* 线的位置：约 -42（偏左）~ +42（偏右），0 = 正中；99 = 一路都没看到（丢线） */
int track_position(void);

/* 有几路压线（0..8） */
int track_count(void);

/* 1 = 最近一次 I2C 读取成功（拿来判断模块接线/地址对不对） */
int track_read_reg(int reg);       /* 读任意寄存器（调试扫描用） */
int track_raw(void);               /* 模块原始字节（调试：核对位序/极性） */
int track_frames(void);            /* 收到的有效数字帧数（调试） */
void track_keepalive(void);        /* 主循环里定期调用：没收到帧就重发命令 */
unsigned track_latch(void);      /* 累计锁存：读到过的位都为 1 */
void     track_latch_clear(void);
int track_ok(void);

#endif /* TRACK_H */
