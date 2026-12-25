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

> **方案 C（2026-11-30）：现在这套引脚是“跑在朋友的循迹车上”的映射**，
> 原来那套（PA5/PB9 LED、PB0/PB1/PA6/PA7 按键、PB10/PB11 OLED）已废弃。
> 依据是他工程里的 `Hardware/App_Config.h`。

| 功能 | 引脚 | 说明 |
|---|---|---|
| OLED SCL / SDA | **PB8 / PB9** | 软件 I2C；他车上屏和 MPU6050 共用这两根，地址 `0x3C` |
| 按键 1（上移） | **PA0** → GND | 他板上的 NEXT 键，内部上拉，按下读到 0 |
| 按键 2（下移） | **PA1** → GND | 他板上的 CONFIRM 键 |
| 按键 3（进入） | **PC14** → GND | **需要飞线加一个按键** |
| 按键 4（返回） | **PC15** → GND | **需要飞线加一个按键** |
| LED 1 | **PA2**（外接） | **高电平点亮**，PA2 → 330Ω → LED → GND |
| LED 2 | **PB5** → 330Ω → LED → GND | 高电平点亮，**需要外接一个 LED** |
| 电机 / 灰度 / 超声波 / 舵机 | 见下方“对方板子的引脚表” | 本次没接，第 4 项再接 |

> 对方板子的完整引脚（来自他的 `App_Config.h`）：
> 电机 TB6612 `PB14/PB15`（左）、`PB13/PB12`（右）、PWM `PA8/PA11`（TIM1，1 kHz）；
> 灰度 `PA4/PA5/PA12/PB0/PB1`（数字量，黑线为高）；编码器 `PA6/PA7`、`PB7/PB6`；
> 超声波 `PA9/PA10`；蜂鸣器 `PA3`（低电平响）；蓝牙 `PB10/PB11`（USART3，9600）。

> **调试串口**：USART1 `PA9=TX`，115200 8N1。朋友车上 PA9/PA10 是超声波，
> 用串口看日志前先把超声波两根线拔掉。没跑车时每秒打一行 `hb`，
> 跑起来后每 50ms 打一行 `mask,pos,st,l,r`（`st`: 0正常 1原地转 2环岛 3丢线 4全黑）。
>
> 供电只选一种：ST-Link 的 3.3V 或板子的 USB，不要同时接。
> **烧他的板子之前先 `st-flash read` 备份他原来的固件**。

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

## 六边形与直角调试

在仓库根目录运行 `make -C firmware/hw test-follow`，用本机 C 编译器回放灰度数据，无需接车。
下表中的掩码来自 `track_mask()`，最低位是 X1，压黑线为 1。

| 场景 | 灰度示例 | 动作 |
|---|---|---|
| 确认两个十字并离开十字后 | X1 与 X4 或 X5 同亮，如 `0x19` | 左转上岛 |
| 同上 | X8 与 X4 或 X5 同亮，如 `0x98` | 右转上岛 |
| 上岛满 2 秒后 | X1 与 X4 或 X5 同亮，如 `0x09` | 立即右转下岛 |
| 同上 | X8 与 X4 或 X5 同亮，如 `0x90` | 立即左转下岛 |
| 普通直角或岛内顶点 | `0x1F → 0x01` | 先慢行，X4、X5 都灭就左轮反转，中线仍亮最多等 35 ms。右转镜像 |
| 丢线前有明确方向 | `0x1F → 0x00` 或 `0x04 → 0x00` | 慢行，连续全灭 10 ms 后左转，右转镜像 |
| 断路或通信失败 | 从居中直接全灭，或读取失败 | 不触发反转，连续通信失败 100 ms 停车 |

主线上若先看到单侧外沿且中线已灭，慢行等待 10 ms（`EDGE_PROBE_MS`），给斜着进入十字留出判断时间。
普通直角和岛内顶点反转 PWM 为 ±360。左转看 X5，右转看 X4，退出探头先灭后亮、
压线不超过 3 路且已转满 30 ms 后，反向输出 PWM 180（`COUNTER_PWM`）持续 10 ms（`COUNTER_MS`），再恢复正向循迹。
将 `COUNTER_MS` 调成 0 可关闭反打。反转超时、十字接管、上下岛定时转向均跳过反打。
反转最多 500 ms。普通丢线或反转超时仍全灭时，
左轮 PWM 为 360，右轮为 390，包含 `RIGHT_TRIM_STRAIGHT` 的 30 点补偿。
基础 PWM 由 `STRAIGHT_PWM` 设置。正常直道仅 X4、X5 同时压线时，左右轮为 540 / 570，长直道提速后为 620 / 668。

普通循迹按压线探头的平均位置算差速。X2～X7 的位置依次为 −50、−30、−10、10、30、50。
偏移绝对值前 10 个单位乘 `CENTER_KP`（5），超出的部分乘 `BEND_KP`（13），两项相加，
上限为 `TURN_MAX_PWM`（560）。下表为右偏时的纠偏量，左偏镜像，均不含右轮机械补偿。

| 压线探头 | 从居中开始的首帧纠偏 | 持续压线的目标纠偏 |
| --- | ---: | ---: |
| X5 | 0（第 3 帧开始为 8） | 50 |
| X5 + X6 | 78 | 180 |
| X6 | 148 | 310 |
| X6 + X7 | 218 | 440 |
| X7 | 288 | 560 |

偏移绝对值在 1～10 时，同侧连续 `CENTER_CONFIRM_FRAMES`（3）帧才开始纠偏。
按 5 ms 采样，从首次偏移到开始纠偏相隔 10 ms。X4、X5 交替单亮时保持直行，双亮立即清零。
从折线收回到单灯时也先撤掉原差速。偏移超过 10 时当拍响应，无需等待确认。
每 5 ms 最多增加 `CENTER_STEP_PWM`（8）加上超出 10 的偏移量乘 `BEND_STEP_GAIN`（7）。
回中立即收力，换侧从零起算。先减慢内轮，降到 `INNER_MIN_PWM`（150）后再提高外轮速度。
偏移绝对值超过 10 就取消长直道加速，回中后重新计时。直线来回摆时可先调低 `CENTER_STEP_PWM`，
折线转向不足时可调高 `BEND_KP`，响应太晚时再调高 `BEND_STEP_GAIN`。第一岛右弧单独使用 `ARC_` 参数。

直角反打结束后，只有 X4、X5 中的一路或两路亮时，使用普通直线速度和上述微偏确认规则。
偏到中线以外时，以 `RECOVER_PWM`（420）为基速，两轮按重心分别加减
`RECOVER_GAIN`（4）乘以偏移量。即使只剩 X1 或 X8 亮也保持双轮正转。偏到 X3/X6 或更远后全灭，
先维持原差速，连续全灭满 `RECOVER_GAP_MS`（30 ms）才原地找线。仅中线亮后全灭仍直走。
主线上仅 X4 和 X5 同时亮满 5 帧（约 25 ms），才恢复外沿单亮触发反转。若下一弯单侧
X1～X4 或 X5～X8 连续压黑，只需先回中 2 帧（约 10 ms），或距上次反转结束满 150 ms。
岛内顶点保留 150 ms 后凭单侧外沿起转的规则。

八路全灭时，优先按已登记的 X1/X8 方向找线。若高速时跳过外沿，仅在上一帧只有 X2/X3 或只有 X6/X7
压线时按对应方向找线。等待期间重新见线就取消丢线反转，已在反转的弯不重复等待。

主线十字每 5 ms 采样一次。第一帧至少 7 路压黑时先直行，暂停普通反转。下一帧仍有至少 7 路压黑，
才锁定、计数并取消原反转。只有一帧时可恢复原转向。读取失败会重置确认。六路及以下不会计数。

过十字后，连续 2 帧窄线（约 10 ms）再遇到单侧 X1～X4 或 X5～X8 连续压黑，即可提前解除十字锁。
其它图案仍需 5 帧窄线（约 25 ms）解锁。十字计数独立去重，需连续 10 帧窄线才允许计下一个十字。

上下岛时外沿与中线之间要有白色间隔，连续宽黑按直角或十字处理。LED2 亮表示已确认两个十字，
LED1 从上岛触发亮到识别出口。下岛按当前帧的外沿方向反向转弯，转完后按原设置直行 600 ms。

岛内先用完整的八路读数判断出口。未触发下岛时，右岛只用 X8 触发顶点反转，左岛只用 X1。
反侧外沿单独扫到主线时不触发反转，也不影响位置计算，X2～X7 继续纠偏。

第一次下岛直行结束后，针对紧接着的右圆弧单独处理。窄线偏到 X6 时开始减速，扫到 X7 或 X8 后
按压线重心做双轮正向差速。基速由 `ARC_PWM`（420）设置，`ARC_GAIN`（3）调节外侧探头压线时的转弯力度。
回中后用 `ARC_CENTER_MS`（180 ms）逐步恢复正常直行，再重新计算长直道提速时间。
短暂全灭时保持上一次差速，持续 30 ms 后交回丢线处理。十字、宽黑直角或分支仍按原逻辑处理。
圆弧控制最长 2.5 秒，第二次下岛不启用。

第二次下岛的 600 ms 直行结束后，不再识别新岛，开始单独计数终点十字。前两个直行通过，
第三个十字通过复核后立即停车并记录圈时。同一十字只记一次，出岛冷却不影响计数。

在 `src/follow.c` 中，上岛反转 `JUNCTION_IN_MS` 为 65 ms（目标约 30°），下岛反转 `JUNCTION_OUT_MS` 为 90 ms，两轮 PWM 均为 ±360。
上岛转完后直行 350 ms，`AFTER_STRAIGHT_UP_PWM` 为 420，右轮加补偿后为 450。
实车转过头就减 5 ms，转不足就加 5 ms。若到顶角 LED1 没亮，先检查十字计数和探头图案。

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
`led2_set()`、`keys_scan()`。

## 文件

| 文件 | 说明 |
|---|---|
| `Makefile` | `arm-none-eabi-gcc` 构建、`objcopy` 出 hex/bin、`st-flash` 烧录 |
| `linker.ld` | 64 KB Flash / 20 KB RAM；中断向量表放 Flash 最前面 |
| `src/startup.c` | 复位处理：把 `.data` 从 Flash 搬到 RAM、`.bss` 清零、跳 `main`；向量表 |
| `src/regs.h` | RCC / GPIO / TIM / USART / SysTick 的寄存器定义（不依赖 CMSIS） |
| `src/hw.c` / `hw.h` | 时钟、SysTick 时基、延时、两颗 LED（PA5 / PB9）、四键扫描（**本人写**） |
| `src/main.c` | 板端主循环：5 ms 扫键 → `menu_key` → 喂真实 dt → 脏了才重画（AI 写的接线层） |
| `src/stub.c` | 给 `action.c` 的 `printf` / `time` 提供空实现，板端没有 libc（AI 写的接线层） |
| `src/menu_board.c` | `menu_render()`：把 `lines[][]` 画到 OLED 并整屏刷新；巡线屏底部画 8 路传感器条 |
| `src/motor.c` / `motor.h` | TB6612 方向脚（PB12~PB15）+ TIM1 PWM（PA8/PA11，1 kHz） |
| `src/track.c` / `track.h` | 八路灰度（I2C 0x12，PB10/PB11 软 I2C）、掩码 `track_mask()` |
| `src/follow.c` | 按重心分段线性纠偏、直角反转和出弯回线、左右上/下岛、十字计数 |
| `src/usart.c` / `usart.h` | 调试串口 USART1（PA9=TX / PA10=RX），115200；停车时每秒 `hb` |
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
