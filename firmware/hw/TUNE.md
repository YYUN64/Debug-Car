# 台架调参固件（tune_fw）

> 目标：用 [llm-pid-tuner](https://github.com/KINGSTON-115/llm-pid-tuner) 在 PC 上调轮速 PID。
> 和菜单固件**分开编译**，互不影响；同一份源码，两套入口。

## 1. 编译 / 烧录

```bash
cd ~/git/Debug-Car
nix-shell --run 'make -C firmware/hw tune'          # -> firmware/hw/tune_fw.bin
nix-shell --run 'make -C firmware/hw tune_flash'    # st-flash 写 0x08000000
```

菜单固件照旧：`make -C firmware/hw` → `menu_fw.bin`。

> 本机 nix 缓存目录是只读的，跑之前先 `export XDG_CACHE_HOME=~/git/.nixcache`，
> 否则会报 `attempt to write a readonly database`。

## 2. 台架接线（必须先做）

- **车轮悬空**（车架垫起来，轮子离地），否则一收到 SET 就窜出去；
- 电机线、编码器线插好（左 PA6/PA7，右 PB7/PB6）；
- USB 转串口接 PA9（TX）/ PA10（RX），共地；
- 任何按键按下 = 立即停车。

## 3. 固件行为

- 上电打印 `# tune fw ready (wait SET)`，此时 **PWM 一直是 0**，只在等指令；
- 收到第一条 `SET P:.. I:.. D:..` 才“上膛”，开始按 50ms 节拍跑闭环；
- 每 50ms 打印一行 CSV：
  ```
  5023,120,118,632,-2,2.000,0.100,0.050
  时间ms,目标,实测ticks,输出PWM,误差,P,I,D
  ```
- 60 秒没有新指令自动停车；`STOP` 指令、任意按键也停车；
- 增益在固件里限幅：P ≤ 100、I ≤ 50、D ≤ 50（工具那边 `PID_LIMITS` 是 P≤1000，靠这里兜底）；
- **每收到一条 `SET`，输出清零重新爬升** —— 这是故意的：工具每轮只有 5 秒数据，
  如果一直稳态，它看到的是"没有响应"，参数无从归因。所以你会看到轮子每轮开头
  短暂掉速、0.5 秒内爬回去，这是阶跃激励，不是 bug。

## 4. PC 端

```bash
python -m pip install -r requirements.txt      # 或者只装 pyserial + requests，走 --plain
```

`config.json` 关键项：

```json
{
  "SERIAL_PORT": "AUTO",
  "BAUD_RATE": 115200,
  "HARDWARE_PROFILE": "generic_serial_csv",
  "LLM_PROVIDER": "openai",
  "LLM_API_BASE_URL": "https://api.deepseek.com/v1",
  "LLM_MODEL_NAME": "deepseek-chat",
  "LLM_API_KEY": "sk-...",
  "BUFFER_SIZE": 100,
  "MAX_TUNING_ROUNDS": 20,
  "PID_LIMITS": {
    "default": {
      "p": {"min": 0, "max": 20, "max_increase_ratio": 1.5},
      "i": {"min": 0, "max": 5,  "max_increase_ratio": 1.5},
      "d": {"min": 0, "max": 2,  "max_increase_ratio": 1.5}
    }
  },
  "GOOD_ENOUGH_AVG_ERROR": 5,
  "GOOD_ENOUGH_STEADY_STATE_ERROR": 3,
  "GOOD_ENOUGH_OVERSHOOT": 15,
  "REQUIRED_STABLE_ROUNDS": 3
}
```

然后：

```bash
python tuner.py --plain          # 纯终端，不装 textual / PySide6 也能跑
```

> 阈值是按“ticks/50ms”这个量纲改过的：平均误差 5、稳态误差 3、超调 15%。
> 默认值是按温度（0~500）写的，直接用会一直判“没调好”。

## 5. 调完怎么用

工具最后会打印最佳 P/I/D。三种用法，从轻到重：

1. **只记录**：写进 `NEXT.md`，作为 6.4 的实验数据；
2. **接进菜单固件**：把 `speed.c` 一起编进去，循迹时用速度环替代 `STRAIGHT_PWM` 定值；
   这一步会改 `follow.c` 的驱动方式，属于新改动，先别急；
3. **写死参数**：把最佳增益改成 `tune_init()` 里的常数，删掉串口 SET 分支（录像前必须做，
   赛题要求同一版程序、录制中不得改参数）。

## 6. 已知取舍

- 50ms 是一次控制 + 一次上报；打印 8 个字段约 5ms，占 10% 的采样窗口，
  期间主循环还在 `encoder_update()`，但极端高转速下仍可能丢几个计数；
- 只用左轮数据上报，两轮吃同一组 PWM——台架就是为了调“一组参数”；
- 增益是 RAM 的，断电丢；要掉电保存得另做 Flash（6.2 那 5 分）。
