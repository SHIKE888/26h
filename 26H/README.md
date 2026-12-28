# 26H STM32F411 循迹小车 — 项目文档

## 硬件平台

- **主控**: STM32F411CEU6 (HSE 25MHz → SYSCLK 100MHz)
- **电机驱动**: TB6612 (双路PWM+方向控制)
- **编码器**: 500线 GMR ×2 (4倍频 = 2000脉冲/转)
- **循迹传感器**: 8路红外 (带反相器, 低电平=黑线)
- **显示**: 0.96" OLED SSD1306 (I2C1, 128×64)
- **按键**: PA0 (短按启动/解除, 长按急停)

## 引脚映射

| 功能 | GPIO | 外设 | 备注 |
|------|------|------|------|
| OLED_SCL | PB8 | I2C1 | |
| OLED_SDA | PB9 | I2C1 | |
| MA1 | PB12 | GPIO | 电机A方向1 |
| MA2 | PB13 | GPIO | 电机A方向2 |
| MB1 | PB14 | GPIO | 电机B方向1 |
| MB2 | PB15 | GPIO | 电机B方向2 |
| MA_PWM | PB3 | TIM2_CH2 | 电机A PWM |
| MB_PWM | PA15 | TIM2_CH1 | 电机B PWM |
| MA_ENC_A | PB4 | TIM3_CH1 | 电机A编码器A相 |
| MA_ENC_B | PB5 | TIM3_CH2 | 电机A编码器B相 |
| MB_ENC_A | PB6 | TIM4_CH1 | 电机B编码器A相 |
| MB_ENC_B | PB7 | TIM4_CH2 | 电机B编码器B相 |
| TRACE0 | PA4 | GPIO | 循迹0 (最右) |
| TRACE1 | PA5 | GPIO | 循迹1 |
| TRACE2 | PA6 | GPIO | 循迹2 |
| TRACE3 | PA7 | GPIO | 循迹3 |
| TRACE4 | PB0 | GPIO | 循迹4 |
| TRACE5 | PB1 | GPIO | 循迹5 |
| TRACE6 | PB2 | GPIO | 循迹6 |
| TRACE7 | PB10 | GPIO | 循迹7 (最左) |
| KEY | PA0 | GPIO | 控制按键 |

## 定时器

| 定时器 | 功能 | 配置 | 周期 |
|--------|------|------|------|
| TIM1 | 控制主循环 | PSC=99, ARR=9999 | 10ms |
| TIM2 | 电机PWM | PSC=0, ARR=7199 | ~13.3kHz |
| TIM3 | 编码器A | TI12 编码器模式 | - |
| TIM4 | 编码器B | TI12 编码器模式 | - |

## 状态机

```
                    ┌──────────┐
        short press  │ APP_IDLE │
     ┌──────────────│  "IDL"    │◀─────────┐
     │              └──────────┘           │
     ▼                              short press
┌───────────┐                          │
│APP_TRACKING│  long press    ┌────────┴──┐
│   "RUN"    │──────────────▶│ APP_ESTOP  │
└───────────┘                │   "STP"    │
     │                       └───────────┘
     │  ≥4路黑线急停
     └─────────────────────────▶ APP_ESTOP
```

## OLED 显示布局

```
00000000 IDL          ← 行0: 8路循迹位图 + 状态标签
 10.52s               ← 行1-2: 运行时间 (8×16大字号)
L:+0500/+000498/03200 ← 行3: 左电机 目标/实际/PWM
R:+0500/+000512/03150 ← 行4: 右电机 目标/实际/PWM
E+0002/-0012 BS0600   ← 行5: 误差 + 基础速度
```

## COM8 双向控制（USART2）

PA2 TX / PA3 RX，115200 8N1，ASCII 大写，LF 或 CRLF 结尾。默认静默，单条命令最多 47 字符，等回包后再发下一条。不要同时打开旧版 track_log.py。
安装 pyserial 后在 26H 目录执行 python tools/car.py 进入交互，或 python tools/car.py --port COM8 STATUS 单次查询。
超时不代表未执行：先 STATUS 核实，不自动重发启动或返程。断开串口不会停车；无线链路可能丢包，现场保留物理急停。

| 指令 | 行为 |
|---|---|
| PING / STATUS | 检查通信 / 查询模式、状态、准备、故障、判定、时间和里程。X 为原始像素，AGE 为帧龄 ms，ANG 为目标角百分之一度（暂停时可能是旧值），MASK 为十进制，A/B 为编码器速度。 |
| MODE F3 | 仅 IDLE 静止时选择 F1~F5。F3 自动开平衡回中，轮子不动。 |
| START F3 | 必须匹配当前模式，等 F3 READY=1 后发送。F1~F5 均复用实体确认键逻辑，F5 先采样再运行。以回复的 RUN / SAMPLE 等状态为准。 |
| STOP | 运行或准备时终止、刹车并进入 ESTOP，标定及调零需本地操作。 |
| ACK | HOLD 或 ESTOP 刹车结束、双轮静止后退回 IDLE，不启动。 |
| RETURN F3 | 仅 F3 正常跑完 745 拍后 HOLD（FAIL=0，或仅入弯/前向判定未通过 FAIL=1）、无故障、车未搬动、仍在线且静止时主动发送；沿用里程以 F1 循迹返程。先确认赛道畅通，不能先 ACK。超时、丢帧、丢线、故障仍拒绝。 |
| LOG ON / LOG OFF | 开启/关闭 20 Hz 状态流，默认关闭。开启后以 `D,` 开头的 CSV 行持续输出，`OK`/`ERR` 命令回复仍单独成行；主机可用 `python tools/log_run.py --out build/f3.csv START F3` 一次启动并记录。 |
| GET / DEFAULT | 读回参数 / 恢复默认。 |
| SET KP 240 | 修改单个参数；只在 IDLE/HOLD 且轮子静止时写入，下次 F3 发车生效。仅保存在 RAM，复位恢复默认。 |

F3 行驶参数为整数：KP 100~400（默认 240）、KV 50~180（105）、FF 0~1200（700），均为实际值 ×1000；SLEW 300~1500（900），单位 0.001°/10ms；BIAS -500~500（0），单位 0.01°。不改变静止回中、行程保护或其他模式。

`LOG ON` 的 `D,` 行固定 28 列：`t_ms,state,mode,mm,fwd,yaw_mrad,curve,x_mm,v_mm,target_mm,ang_cdeg,feed_mdeg,rawx,age,mask,ta,tb,sa,sb,turn,ready,fault,fail,kp,kv,ff,slew,bias`。
`t_ms` 为本次发车毫秒，`state` 0 IDLE / 1 RUN / 2 HOLD / 3 ESTOP / 4 CAL / 5 ZERO / 6 SAMPLE，`mode` 1~5 为 F1~F5；`mm/fwd` 为里程与 F3 前向投影 mm，`yaw_mrad` 为航向 mrad，`curve` 为入弯连续拍数；`x_mm/v_mm/target_mm` 为滤波球位/速度/目标 mm，`ang_cdeg` 为指令角 0.01°，`feed_mdeg` 为纵向前馈 0.001°；`ta/tb/sa/sb` 为左右目标/实测轮速，`turn` 为循迹转向，最后五项为当前 F3 参数。串口偶发丢包按行判断，采集脚本会跳过坏行。

注意：`LOG ON` 期间不要再周期轮询 STATUS，先 `LOG OFF` 再发普通查询；`STOP` 仍随时生效。

## 快速调参 (`track.h`)

| 宏 | 默认值 | 说明 |
|----|--------|------|
| `TRACK_BASE_SPEED_DEFAULT` | 600 | 基础速度 (编码器原始值) |
| `TRACK_TURN_LIMIT_DEFAULT` | 1500 | 转弯差速上限 |
| `TRACK_LINE_KP_DEFAULT` | 0.075f | 循迹比例增益 |
| `TRACK_LINE_KI_DEFAULT` | 0.0002f | 循迹积分增益 |
| `TRACK_LINE_KD_DEFAULT` | 0.8f | 循迹微分增益 |

## 速度闭环 (`motor.h`)

| 宏 | 默认值 | 说明 |
|----|--------|------|
| `SPEED_PID_KP` | 0.5f | 速度比例增益 |
| `SPEED_PID_KI` | 0.1f | 速度积分增益 |
| `SPEED_PID_KD` | 0.0f | 速度微分增益 |
| `MOTOR_A_DIR_INVERT` | 0 | 电机A方向反转 |
| `MOTOR_B_DIR_INVERT` | 0 | 电机B方向反转 |

## 编码器 (`encoder.h`)

| 宏 | 默认值 | 说明 |
|----|--------|------|
| `ENCODER_A_INVERT` | 0 | 编码器A极性反转 |
| `ENCODER_B_INVERT` | 0 | 编码器B极性反转 |
| `ENCODER_SPEED_ALPHA` | 0.2f | 速度低通滤波 (0=无滤波) |

## 速度衰减策略

- 0~15秒: 100% 全速
- 15~16秒: 线性过渡到 50%
- 16秒+: 每秒再降 1%, 下限 40%
- 重新启动时恢复全速

## 编译配置 (Keil MDK)

1. Include Paths 添加: `User`, `User/OLED`, `User/Motor`, `User/Encoder`, `User/Control`, `User/Trace`, `User/Key`, `User/delay`
2. 添加所有 `User/**/*.c` 源文件
3. CubeMX: TIM1 ARR=9999, 开启 Update Interrupt
4. 调试模式: Serial Wire (SWD)
