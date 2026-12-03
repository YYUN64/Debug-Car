/**
  ******************************************************************************
  * @file    i2c_bus.h
  * @brief   软件 I2C 总线（PB11 = SCL，PB10 = SDA），OLED 与 8 路灰度共用
  *
  * 实现在 oled.c 里（原语已在那里），这里只导出给别的设备用：
  *   OLED  : 地址 0x3C
  *   灰度  : 地址 0x12，寄存器 0x30 读 8 路状态，0x01 写 1 进校准
  ******************************************************************************
  */

#ifndef I2C_BUS_H
#define I2C_BUS_H

#include <stdint.h>

void i2c_bus_init(void);

/** @brief 写寄存器：addr7 是 7 位地址（不含读写位） */
int i2c_write_reg(uint8_t addr7, uint8_t reg, const uint8_t *data, uint16_t n);

/** @brief 读寄存器：addr7 是 7 位地址 */
int i2c_read_reg(uint8_t addr7, uint8_t reg, uint8_t *buf, uint16_t n);

/** @brief 探测：返回 1 = 有应答（用于扫地址） */
int i2c_probe(uint8_t addr7);

#endif /* I2C_BUS_H */
