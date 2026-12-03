/**
  ******************************************************************************
  * @file    encoder.c
  * @brief   编码器——**本人板暂未接入**（PA6/PA7 已给按键 4/3 用）
  *
  * 保留接口，全部返回 0，方便 follow.c / 日志继续编译；
  * 以后接编码器时在这里实现（建议 PB6/PB7 或外加定时器捕获）。
  ******************************************************************************
  */

#include "encoder.h"

void encoder_init(void)
{
}

void encoder_update(void)
{
}

int encoder_left(void)
{
	return 0;
}

int encoder_right(void)
{
	return 0;
}
