# 板端固件：arm-none-eabi-gcc 构建，st-flash 烧录（工具链在仓库根目录的 nix-shell 里）
#
#   make                 中文版（12px 字库）      -> menu_fw.bin
#   make LANG=en         英文版（5x7 ASCII 字库）  -> menu_fw.bin
#   make flash           烧到 0x08000000
#
# 分工：菜单逻辑在 ../menu（menu.c / action.c，本人编写）；
# 本目录负责“接线”：
#   src/main.c        主循环（扫键 / 喂时间 / 脏了才重画）
#   src/stub.c        给 action.c 的 printf / time 补空实现（板端没有 libc）
#   src/menu_board.c  menu_render()：把 menu.c 填好的 lines[][] 画到 OLED
#   src/oled.c、gfx_*.c、font*.c   SSD1306 驱动与字库（模板）

TOOLCHAIN ?= arm-none-eabi-
HOSTCC  ?= cc
CC      := $(TOOLCHAIN)gcc
OBJCOPY := $(TOOLCHAIN)objcopy
SIZE    := $(TOOLCHAIN)size

# 字库二选一：gfx.c 和 gfx_zh.c 接口相同，不能同时编
LANG ?= zh

SRCS := src/main.c src/startup.c src/hw.c src/stub.c src/motor.c src/track.c \
        src/follow.c src/usart.c src/encoder.c src/oled.c src/menu_board.c

ifeq ($(LANG),en)
SRCS += src/gfx.c src/font5x7.c
else
SRCS += src/gfx_zh.c src/font12.c
endif

NAME := menu_fw

CFLAGS  := -mcpu=cortex-m3 -mthumb -O2 -g3 -Wall -Wextra -ffreestanding \
           -fno-builtin -fno-tree-loop-distribute-patterns -std=gnu11 \
           -Isrc -I../menu
LDFLAGS := -T linker.ld -nostdlib -Wl,--gc-sections \
           -Wl,-Map=build/$(NAME).map -Wl,--print-memory-usage

OBJS   := $(patsubst src/%.c,build/%.o,$(SRCS)) \
          build/menu.o build/action.o build/id.o
TARGET := $(NAME).elf

# ---- 台架调参固件：不走菜单，上电等串口 SET，跑轮速 PID ----
TUNE_SRCS := src/main_tune.c src/startup.c src/hw.c src/motor.c src/usart.c \
             src/encoder.c src/speed.c src/tune.c
TUNE_OBJS := $(patsubst src/%.c,build/%.o,$(TUNE_SRCS))
TUNE_NAME := tune_fw
TUNE_TARGET := $(TUNE_NAME).elf

all: $(TARGET) $(NAME).hex $(NAME).bin

test-follow: | build
	$(HOSTCC) -std=c11 -Wall -Wextra -Werror -Isrc -I../menu tests/follow_test.c -o build/follow_test
	./build/follow_test

build:
	mkdir -p build

build/%.o: src/%.c | build
	$(CC) $(CFLAGS) -c $< -o $@

# 菜单逻辑在 ../menu，编到 build/ 下，不复制源码
build/menu.o: ../menu/menu.c ../menu/menu.h ../menu/action.h | build
	$(CC) $(CFLAGS) -c $< -o $@

build/action.o: ../menu/action.c ../menu/action.h | build
	$(CC) $(CFLAGS) -c $< -o $@

build/id.o: ../menu/id.c ../menu/id.h ../menu/menu.h | build
	$(CC) $(CFLAGS) -c $< -o $@

$(TARGET): $(OBJS) linker.ld | build
	$(CC) $(CFLAGS) $(LDFLAGS) $(OBJS) -o $@
	$(SIZE) $@

$(NAME).hex: $(TARGET)
	$(OBJCOPY) -O ihex $< $@

$(NAME).bin: $(TARGET)
	$(OBJCOPY) -O binary $< $@

# ---- 台架调参固件 ----
tune: $(TUNE_TARGET) $(TUNE_NAME).hex $(TUNE_NAME).bin

$(TUNE_TARGET): $(TUNE_OBJS) linker.ld | build
	$(CC) $(CFLAGS) -T linker.ld -nostdlib -Wl,--gc-sections \
	      -Wl,-Map=build/$(TUNE_NAME).map -Wl,--print-memory-usage \
	      $(TUNE_OBJS) -o $@
	$(SIZE) $@

$(TUNE_NAME).hex: $(TUNE_TARGET)
	$(OBJCOPY) -O ihex $< $@

$(TUNE_NAME).bin: $(TUNE_TARGET)
	$(OBJCOPY) -O binary $< $@

tune_flash: $(TUNE_NAME).bin
	st-flash write $(TUNE_NAME).bin 0x08000000

# 需要先装 stlink 工具（st-flash）
flash: $(NAME).bin
	st-flash write $(NAME).bin 0x08000000

clean:
	rm -rf build $(NAME).elf $(NAME).hex $(NAME).bin

.PHONY: all clean flash tune tune_flash test-follow
