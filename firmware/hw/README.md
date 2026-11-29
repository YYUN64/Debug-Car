# hw —— STM32F103C8T6 板端工程（寄存器裸机）

仓库里的板端工程：**不依赖 HAL / PlatformIO / CMSIS**，直接用寄存器，
用 `arm-none-eabi-gcc` + 手写 `linker.ld` + `Makefile` 构建。
对应赛题第 1、2 项的硬件侧；第 3 项串口、第 4 项巡线以后也接在这里。

> 赛题没有指定开发板和技术路线（答疑：只有推荐）；这里用 F103C8T6 是自选，
> 寄存器裸机也能完成赛题，HAL / PlatformIO 只是备选。

> **当前状态（2026-11-29，第 48 周）：完整固件已跑通。**
> 产物 `menu_fw.bin`（9592 B Flash / 3012 B RAM）：主菜单 7 屏、LED 控制屏
> （1/2/4 直接控制 + 实时状态行）、信息屏三行；按键四路消抖、SysTick 1 ms、
> 软件 I2C 接 SSD1306 全部在板上验证过。
> `main.c` 已从“按住 PB1 点亮 PA5”的验证版换成板端主循环。
>
> 完整菜单固件此前在仓库外的试验工程里跑通过（英文 / 中文两版）；
> 仓库内这份按“底层自己写、显示层复用现成模板”的方式重做，
> 所以现在还不能直接烧出菜单。

## 接线

| 功能 | 引脚 | 说明 |
|---|---|---|
| OLED SCL / SDA | **PB11 / PB10** | 软件 I2C（GPIO 翻转，不占用硬件 I2C 外设） |
| OLED VCC / GND | 3V3 / GND | SSD1306 128×64，地址 `0x3C`（初始化时也会探 `0x3D`） |
| 按键 1（上移） | **PB1** → 另一端 GND | 内部上拉，按下读到 0 |
| 按键 2（下移） | **PB0** → 另一端 GND | 同上 |
| 按键 3（进入 / 执行） | **PA7** → 另一端 GND | 同上 |
| 按键 4（返回） | **PA6** → 另一端 GND | 同上 |
| LED 1 | **PA5** → 330Ω → 红色 LED → GND | **高电平点亮** |
| LED 2 | **PB9** → 330Ω → 红色 LED → GND | **高电平点亮**；PA4 曾试过但无输出（原因未查明），已弃用 |
| 板载 LED | **PC13** | 低电平点亮；只作“屏幕没应答”的故障闪灯 |
| 串口 | 未接 | USB-TTL 已到；固件里还没有 USART 代码，等第 3 项 |

> 现在用的是“屏幕 + 按键一体”的模块。为了配合模块接线，I2C 先用 **GPIO 软件模拟**
> （`PB11 = SCL`、`PB10 = SDA`），方便自己调时序；芯片自带的 I2C 外设还没用上。
>
> 没有按键模块时，**用一根杜邦线把 PB1（或 PB0 / PA7 / PA6）碰一下 GND** 就是按了一次。
> 供电只选一种：ST-Link 的 3.3V 或板子的 USB，不要同时接。

## 构建 / 烧录

```bash
cd firmware/hw

make             # 产物：menu_fw.elf / menu_fw.hex / menu_fw.bin（中文版）
make LANG=en     # 英文版（5x7 字库）
make flash       # st-flash write menu_fw.bin 0x08000000
```

工具链在仓库根目录的 `nix-shell` 里（`gcc-arm-embedded` + `stlink`）：

```bash
cd ~/git/Debug-Car
nix-shell --run 'make -C firmware/hw'
nix-shell --run 'make -C firmware/hw flash'
```

工具链不在 PATH 时也可以指定：

```bash
make TOOLCHAIN=/path/to/gcc-arm-none-eabi/bin/arm-none-eabi-
```

> **构建内容（2026-11-29）**：本目录编 `main.c / startup.c / hw.c / stub.c /
> oled.c / menu_board.c`，加上 `../menu/menu.c` 和 `../menu/action.c`（不复制源码），
> 字库按 `LANG` 二选一（默认中文 `gfx_zh.c + font12.c`），产物 `menu_fw.bin`。
> `stub.c` 给 `action.c` 里的 `printf` / `time` 补空实现，所以**不用改 `action.c`**。
> 当前体积：Flash 8800 B / RAM 3004 B。

## 当前进度（2026-11-29）

| 实验 | 状态 | 做了什么 |
|---|---|---|
| E1 点亮 PA5 | ✅ | `hw_init()` 开 GPIOA 时钟、`CRL` 把 PA5 配成推挽输出；`led1_set()` 用 `BSRR` / `BRR` |
| E2 空循环闪灯 | ✅ | 验证过“能按时间翻转”，后来被按键版替换 |
| E3 读 PB1 | ✅ | PB1 配成上拉输入，按下读 0 |
| E4 按键消抖 | ✅ | `keys_scan()` 四路，每 5 ms 调一次、连续 3 次一致才算按下，只报“刚按下” |
| E5 SysTick 1ms | ✅ | `SysTick_Handler` / `millis()` / `delay_ms()`；`LOAD=7999`、`CTRL=7` |
| 接 OLED | ✅ | `oled.c` + `gfx_zh.c` + `font12.c`，软件 I2C（PB11/PB10），地址 0x3C |
| 接菜单 | ✅ | `menu.c` / `action.c` / `id.c` 一起编译；`stub.c` 给 `printf` / `time` 补空实现 |
| 第 2d 状态显示 | ✅ | `build_led()` 第 4 行写 `LED1 亮 LED2 灭`，`menu_tick` 状态变即置脏 |

`hw.h` 里定好的接口：`hw_init()`、`delay_ms()`、`millis()`、`led1_set()`、
`led2_set()`、`keys_scan()`、`key1_pressed()`（PB1 的调试用单键读取）。

## 文件

| 文件 | 说明 |
|---|---|
| `Makefile` | `arm-none-eabi-gcc` 构建、`objcopy` 出 hex/bin、`st-flash` 烧录 |
| `linker.ld` | 64 KB Flash / 20 KB RAM；中断向量表放 Flash 最前面 |
| `src/startup.c` | 复位处理：把 `.data` 从 Flash 搬到 RAM、`.bss` 清零、跳 `main`；向量表 |
| `src/regs.h` | RCC / GPIO / I2C / SysTick 的寄存器定义（不依赖 CMSIS） |
| `src/hw.c` / `hw.h` | 时钟、SysTick 时基、延时、两颗 LED（PA5 / PB9）、四键扫描（**本人写**） |
| `src/main.c` | 板端主循环：5 ms 扫键 → `menu_key` → 喂真实 dt → 脏了才重画（AI 写的接线层） |
| `src/stub.c` | 给 `action.c` 的 `printf` / `time` 提供空实现，板端没有 libc（AI 写的接线层） |
| `src/menu_board.c` | `menu_render()`：把 `lines[][]` 画到 OLED 并整屏刷新 |
| `src/oled.c` / `oled.h` | 软件 I2C（PB11 / PB10）+ SSD1306 初始化、整屏按页刷新 |
| `src/gfx.c` / `gfx.h` | 1 KB 显存 + 5x7 ASCII 文字（`gfx_text()` 等） |
| `src/gfx_zh.c` + `font12.c` / `font12.h` | 12px 中文点阵，接口与 `gfx.c` 完全相同，编译时二选一 |
| `src/font5x7.c` / `font5x7.h` | 英文 5x7 点阵 |
| `src/menu_board.c` | 板端 `menu_render()`：清屏、标题居中、分隔线、菜单行、`oled_flush()` |
| `../menu/menu.c`、`action.c`、`id.c` | 菜单逻辑、动作、信息屏内容；板端与 PC 共用，编成 `build/*.o` |

## 代码来源

- `hw.c`、`main.c`：本人所写，按 E1～E5 逐个实验实现（E1～E3 已在板上验证）。
- `startup.c`、`linker.ld`、`regs.h`、`oled.c`、`gfx.c`、`gfx_zh.c`、
  `font5x7.c`、`font12.c`：复用的模板（AI 生成），本人已逐段读懂用途。
  根 `README.md` 的 `## AI` 有说明。
- `menu_board.c`：板端渲染层，接口和 `menu_pc.c` 一样，只换了绘制方式。

## 已知坑

- **时间不能数循环次数。** `menu_draw()` 整屏刷一次约 120～150 ms（1 KB 显存、软件 I2C），
  主循环一刷屏，按圈数累加的时间就会慢几十倍。时间基准必须是硬件：
  `SysTick` 1 ms 中断里只做 `s_ms++`，主循环用 `millis()` 的差值算实际过了多少毫秒。
- **SysTick 中断里不要调 `menu_draw()`、不要放长循环**，只做计数。
- **软件 I2C 的速率**由 `oled.c` 的 `I2C_DELAY` 决定（现在是 5）：太小会 NACK，
  太大刷得更慢；SSD1306 上限 400 kHz。
- **LED 极性 / 颜色**：PC13 低电平亮，PB9 / PA5 高电平亮，接线和改代码时别搞反。
  红 / 绿 / 黄 LED 的 Vf ≈ 2 V，3.3 V 串 330Ω 约 4 mA，正常；蓝 / 白 Vf ≈ 3.0～3.4 V，
  同样 330Ω 只剩零点几 mA，会很暗甚至不亮 —— 用红灯，或把蓝灯电阻降到 100Ω 以下。
- **启动与链接**：向量表必须在 Flash 最前面；`.data` 的初值在 Flash 里，
  由 `Reset_Handler` 搬到 RAM，少了这一步全局变量初值就是错的。
- **烧录权限**：ST-Link 插上后普通用户可能没权限，需要 udev 规则或临时放开设备权限；
  拔掉后恢复。

## 待办

- [x] E4 / E5 收尾（11-22）：`keys_scan()`、`SysTick_Handler()`、`delay_ms()`、
      `millis()`、`led2_set()`，`hw_init()` 配齐 PB9 / PA5 和四个按键。
- [x] 把 `oled.c` / 字库 / `menu_board.c` 加进 `Makefile`（11-29）。
- [x] 接 `../menu/menu.c` / `action.c` / `id.c`（11-29）：`stub.c` 补 `printf` / `time`，
      主循环把 `millis()` 的差值喂给 `menu_tick()`。
- [x] 第 2d 项：LED 屏第 4 行显示两灯实际状态，状态变即重画（11-29）。
- [ ] 第 3a 项收尾：`var_a` + `a_get()` / `a_set()` + `int_to_text()`，
      学号别留 `114514` 占位（录屏前换真值、录完改回）。
- [ ] 第 3b / 3c：USART1（`PA9=TX` / `PA10=RX`）收发，`GET A` 与写值。
- [ ] 第 4 项：等硬件（灰度 / 电机 / 驱动）。先 1 路灰度上屏，再扩到 5 路。
- [ ] 板端字库按中文 / 英文选对（`gfx.c` 对 `gfx_zh.c`），否则中文画不出来。
- [ ] 第 3 项：加最小 USART1 初始化 + 发送函数（`PA9=TX` / `PA10=RX`）。
