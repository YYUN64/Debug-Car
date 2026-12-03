/**
  ******************************************************************************
  * @file    oled.c
  * @brief   软件 I2C（PB11=SCL, PB10=SDA, ~100kHz）+ SSD1306 初始化、按页刷新
  *
  * 直接用寄存器操作，不依赖 HAL。I2C 时序：HSI 8MHz 下 CCR=40 -> 100kHz。
  ******************************************************************************
  */

#include "oled.h"
#include "i2c_bus.h"
#include "gfx.h"
#include "regs.h"
#include "hw.h"

#define SSD1306_ADDR_3C   0x3CU
#define SSD1306_ADDR_3D   0x3DU

static uint8_t s_addr = 0;
static void (*s_poll)(void) = 0;   /* 刷屏期间的回调，保证控制不停 */
static uint8_t s_tx[1 + GFX_WIDTH];

/* SSD1306 初始化命令序列 */
static const uint8_t k_init_seq[] =
{
    0xAE,        /* 关显示 */
    0x20, 0x00,  /* 水平寻址模式 */
    0xB0,        /* 页地址 = 0 */
    0xC8,        /* COM 扫描方向：从下到上 */
    0x00, 0x10,  /* 列地址 = 0 */
    0x40,        /* 显示起始行 = 0 */
    0x81, 0xCF,  /* 对比度 */
    0xA1,        /* 段重映射：左右不镜像 */
    0xA6,        /* 正常显示 */
    0xA8, 0x3F,  /* 多路复用 = 64 */
    0xA4,        /* 输出跟随显存 */
    0xD3, 0x00,  /* 显示偏移 = 0 */
    0xD5, 0x80,  /* 时钟分频 */
    0xD9, 0xF1,  /* 预充电 */
    0xDA, 0x12,  /* COM 引脚配置 */
    0xDB, 0x40,  /* VCOMH */
    0x8D, 0x14,  /* 电荷泵开 */
    0xAF         /* 开显示 */
};

/* ---------------- 软件 I2C（PB8=SCL, PB9=SDA；方案 C：用朋友车上的屏） ---------------- */

#define SCL_PIN    8U
#define SDA_PIN    9U
#define I2C_DELAY  2      /* 5 → 2：约 2.5 倍速，整屏 ~60ms */

/* 粗略延时：HSI 8MHz 下每圈约 5 个周期，5 圈 ≈ 3µs */
static void i2c_delay(void)
{
    for (volatile int i = 0; i < I2C_DELAY; i++)
    {
    }
}

static void scl_set(int high)
{
    if (high)
    {
        GPIOB->BSRR = (1UL << SCL_PIN);   /* 释放，由模块上的上拉拉高 */
    }
    else
    {
        GPIOB->BRR = (1UL << SCL_PIN);    /* 主动拉低 */
    }
}

static void sda_set(int high)
{
    if (high)
    {
        GPIOB->BSRR = (1UL << SDA_PIN);
    }
    else
    {
        GPIOB->BRR = (1UL << SDA_PIN);
    }
}

static void i2c_init(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_IOPBEN;
    (void)RCC->APB2ENR;

    /* PB8/PB9：开漏输出（0x6），空闲时两条线都由上拉拉高；位段 0~7 */
    GPIOB->BSRR = (1UL << SCL_PIN) | (1UL << SDA_PIN);
    GPIOB->CRH  = (GPIOB->CRH & ~0xFFUL) | 0x66UL;
}

static void i2c_start(void)
{
    sda_set(1);
    scl_set(1);
    i2c_delay();
    sda_set(0);        /* SCL 高时 SDA 下降 = START */
    i2c_delay();
    scl_set(0);
    i2c_delay();
}

static void i2c_stop(void)
{
    sda_set(0);
    i2c_delay();
    scl_set(1);
    i2c_delay();
    sda_set(1);        /* SCL 高时 SDA 上升 = STOP */
    i2c_delay();
}

/* 返回 1 = 收到 ACK，0 = 没应答 */
static int i2c_read_ack(void)
{
    int ack;

    /* SDA 临时改成上拉输入，释放总线等从机拉低（PB9 占 CRH 位段 4~7） */
    GPIOB->BSRR = (1UL << SDA_PIN);
    GPIOB->CRH  = (GPIOB->CRH & ~(0xFUL << 4)) | (0x8UL << 4);
    i2c_delay();

    scl_set(1);
    i2c_delay();
    ack = ((GPIOB->IDR & (1UL << SDA_PIN)) == 0U) ? 1 : 0;
    scl_set(0);
    i2c_delay();

    /* 改回开漏输出 */
    GPIOB->CRH  = (GPIOB->CRH & ~(0xFUL << 4)) | (0x6UL << 4);
    GPIOB->BSRR = (1UL << SDA_PIN);
    i2c_delay();

    return ack;
}

/* 返回 1 = ACK，0 = NACK */
static int i2c_write_byte(uint8_t b)
{
    int i;

    for (i = 0; i < 8; i++)
    {
        if ((b & 0x80U) != 0U)
        {
            sda_set(1);
        }
        else
        {
            sda_set(0);
        }
        b = (uint8_t)(b << 1);

        i2c_delay();
        scl_set(1);
        i2c_delay();
        scl_set(0);
        i2c_delay();
    }

    return i2c_read_ack();
}

static int i2c_write(uint8_t addr7, const uint8_t *data, uint16_t n)
{
    uint16_t i;

    i2c_start();
    if (i2c_write_byte((uint8_t)(addr7 << 1)) == 0)
    {
        i2c_stop();
        return -1;
    }

    for (i = 0; i < n; i++)
    {
        if (i2c_write_byte(data[i]) == 0)
        {
            i2c_stop();
            return -2;
        }
    }

    i2c_stop();
    return 0;
}

/* 读一个字节；ack=1 回 ACK（继续读），0 回 NACK（最后一个） */
static uint8_t i2c_read_byte(int ack)
{
	uint8_t b = 0;
	int i;

	/* SDA(PB9) 切上拉输入，交给从机驱动；位段 4~7 */
	GPIOB->BSRR = (1UL << SDA_PIN);
	GPIOB->CRH  = (GPIOB->CRH & ~(0xFUL << 4)) | (0x8UL << 4);
	i2c_delay();

	for (i = 0; i < 8; i++) {
		scl_set(1);
		i2c_delay();
		b = (uint8_t)((b << 1) | (((GPIOB->IDR & (1UL << SDA_PIN)) != 0U) ? 1 : 0));
		scl_set(0);
		i2c_delay();
	}

	/* 回 ACK/NACK：SDA 改回开漏输出 */
	GPIOB->CRH = (GPIOB->CRH & ~(0xFUL << 4)) | (0x6UL << 4);
	if (ack) {
		GPIOB->BRR = (1UL << SDA_PIN);
	}
	else {
		GPIOB->BSRR = (1UL << SDA_PIN);
	}
	i2c_delay();
	scl_set(1);
	i2c_delay();
	scl_set(0);
	i2c_delay();
	GPIOB->BSRR = (1UL << SDA_PIN);

	return b;
}

/* ---------------- 对外：给 8 路灰度等其它 I2C 设备用 ---------------- */

void i2c_bus_init(void)
{
	i2c_init();
}

int i2c_write_reg(uint8_t addr7, uint8_t reg, const uint8_t *data, uint16_t n)
{
	uint16_t i;
	int ok;

	i2c_start();
	ok = i2c_write_byte((uint8_t)(addr7 << 1));
	if (!ok) { i2c_stop(); return -1; }
	ok = i2c_write_byte(reg);
	if (!ok) { i2c_stop(); return -1; }
	for (i = 0; i < n; i++) {
		ok = i2c_write_byte(data[i]);
		if (!ok) { i2c_stop(); return -1; }
	}
	i2c_stop();

	return 0;
}

int i2c_read_reg(uint8_t addr7, uint8_t reg, uint8_t *buf, uint16_t n)
{
	uint16_t i;
	int ok;

	i2c_start();
	ok = i2c_write_byte((uint8_t)(addr7 << 1));
	if (!ok) { i2c_stop(); return -1; }
	ok = i2c_write_byte(reg);
	if (!ok) { i2c_stop(); return -1; }

	i2c_start();                       /* 重复起始 */
	ok = i2c_write_byte((uint8_t)((addr7 << 1) | 1U));
	if (!ok) { i2c_stop(); return -1; }

	for (i = 0; i < n; i++) {
		buf[i] = i2c_read_byte(i + 1U < n);
	}
	i2c_stop();

	return 0;
}

int i2c_probe(uint8_t addr7)
{
	int ok;

	i2c_start();
	ok = i2c_write_byte((uint8_t)(addr7 << 1));
	i2c_stop();

	return ok;
}

static int send_cmds(const uint8_t *cmds, uint16_t n)
{
    uint8_t buf[32];
    uint16_t i;

    if (n > (uint16_t)(sizeof(buf) - 1U))
    {
        return -1;
    }

    buf[0] = 0x00;
    for (i = 0; i < n; i++)
    {
        buf[i + 1U] = cmds[i];
    }

    return i2c_write(s_addr, buf, (uint16_t)(n + 1U));
}

static int ssd1306_start(uint8_t addr7)
{
    s_addr = addr7;

    if (send_cmds(k_init_seq, (uint16_t)sizeof(k_init_seq)) != 0)
    {
        return -1;
    }

    /* 清屏 */
    gfx_clear();
    oled_flush();
    return 0;
}

/* ---------------- 对外接口 ---------------- */

uint8_t oled_init(void)
{
    i2c_init();
    delay_ms(100);

    if (ssd1306_start(SSD1306_ADDR_3C) == 0)
    {
        return SSD1306_ADDR_3C;
    }
    if (ssd1306_start(SSD1306_ADDR_3D) == 0)
    {
        return SSD1306_ADDR_3D;
    }
    return 0;
}

void oled_set_poll(void (*poll)(void))
{
    s_poll = poll;
}

void oled_flush(void)
{
    const uint8_t *fb = gfx_buffer();

    s_tx[0] = 0x40;

    uint8_t dirty = gfx_dirty_mask();
    uint8_t sent = 0;

    for (uint8_t page = 0; page < 8U; page++)
    {
        if ((dirty & (1U << page)) == 0U)
        {
            continue;                  /* 这一页没变，跳过 → 局部刷新 */
        }

        sent = 1;

        /* 每页之间插一次回调：控制/按键不会被刷屏卡住 */
        if (s_poll != 0)
        {
            s_poll();
        }

        uint8_t cmds[3];
        cmds[0] = (uint8_t)(0xB0U | page);
        cmds[1] = 0x00;
        cmds[2] = 0x10;

        if (send_cmds(cmds, 3) != 0)
        {
            return;
        }

        for (uint16_t i = 0; i < GFX_WIDTH; i++)
        {
            s_tx[i + 1U] = fb[(uint16_t)page * GFX_WIDTH + i];
        }

        if (i2c_write(s_addr, s_tx, GFX_WIDTH + 1U) != 0)
        {
            return;
        }
    }

    if (sent)
    {
        gfx_clear_dirty();
    }
}
