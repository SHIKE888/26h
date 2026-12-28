# 26H 交接｜2026-12-29｜F2 调参暂停，交给后续接手

仓库根见第 9 节。下文除根目录照片外，路径均相对其子目录 26H/。中文沟通。上一轮 F2 调参出现反复，用户已明确“不用你调了”，本轮只更新交接；后续接手请勿无确认连续试错。

## 1. 目标与完成标准
用户原始目标：“响应有点慢，而且收敛效果不好”“串口不再使用遥测，改成双向，可以发送控制指令，不必每次重复烧录”。优化真实滚球、循迹、OLED，迁移 CMake + OpenOCD + Clang，五模式全程多视角 3D、独立计时。
- F1 ≤20s 一圈停线，不平衡；F2 车静止，回中→+5cm 稳 1s→−5cm 保持，≤8s。
- F3 “进入该模式后直接开启平衡到0，按确认开始循迹，不允许手动碰球”；确认后 ≤8s 走完整直线、入弯才算，终点不限，全程稳零。
- F4/F5 ≤30s 一圈停线，全程分别稳零/任意指定点。未指定行驶误差硬阈值，不能只凭计时判通过。

用户补充要求：
- 串口反馈必须 **100Hz、每个控制周期一帧、完整反映控制周期**，可用于参数优化迭代（见第 3 节 41B 二进制帧 + `LOG GET` 补帧）。
- F3 目标：小球全程误差限制 **±5mm**；达到后再开始 F2，顺序 F2→F3→F4→F5。
- 后来改为：**先直接调 F2，F2 调好后 F3 只需要调前馈**。
- **F2 判断标准（用户明确）**：一旦小球越过 **±6cm** 或全程时间 **超过 8s**，判为失败。这是主机评测标准，**不要写死进固件保护**；之前误加的 F2 `travel_limit=60mm`、`g_run_limit=800` 已回退（见 git `ee2c306`）。
- 可以寻找更准确的水平角（之前手调可能不准），旧值 `BAL_LEVEL=-1.1206°` 作为保底值；未验证前不要盲改。

## 2. 当前状态一句话
F2 尚未达标，F3 历史最好仍未到 ±5mm；本轮调参暂停。
- 板上固件版本**未最终确认**：最后成功校验并烧录的是 **remote21**；随后尝试烧录 **remote22** 时 pyocd 断开报错，未取得校验成功日志，但重插接收器后 STATUS 为重启后的 F1 IDLE，故板上可能是 remote21 或 remote22，接手先用只读方式确认。
- 最近一次重新插拔 USB 接收器后的只读状态：
  `OK F1 IDLE READY=0 FAULT=0 FAIL=0 MS=0 MM=0 X=722 AGE=12 ANG=0 MASK=32 A=0 B=0`
  （轮速 A=B=0；X=722 约 +10cm，球在正端附近；参数请重新 `GET`，不要假定）。
- 当前工作区有未提交源码改动（remote22 对应）：`26H/User/Task/ball_balance.c`（F2 demo 步进速度 60rpm）与 `26H/User/Task/ball_loop.h`（F2 自定义速度环 VMAX=32、base 增益 0.28、F2 slew=0.002*SLEW 上限 2.5°/tick、静止 `still` 阈值 2.1/1.8mm 等）。这些 remote22 改动**未经实车验证**；`git HEAD=ee2c306` 对应 remote20 源码。

## 3. 已完成并验证的部分
### 3.1 串口 100Hz 完整状态日志与主机工具
- `Core/Src/remote.inc`：`LOG ON` / `LOG OFF` / `LOG GET <seq>`；每 10ms TIM1 控制周期一帧 41 字节二进制帧，TIM1 ISR 顶部 `log_capture()` 抓取上一周期状态并写入 32 槽 TX 环，USART2 TX DMA 链式发送，`respond()` 发 ASCII 前 abort 日志 DMA。
- 帧格式：`A5 5A | seq u16 | flags u8 | fault u8 | ms u16 | mm u16(0.1mm) | fwd i16(0.1mm) | yaw i16(mrad) | curve u8 | x i16(0.1mm) | v i16(0.1mm/s) | tgt i16(0.1mm) | ang i16(0.01°) | feed i16(0.001°) | rawx u16 | age u8 | mask u8 | ta,tb,sa,sb i16 | turn i16(0.1count) | CRC16-CCITT(字节2..38)@39..40`，均小端；`flags`: state=bits0..2, mode=bits3..5, ready=bit6, fail=bit7（注意 mode 字段是 0 基，F1=0…F5=4）。
- 2048 帧历史环 `log_hist` + 会话号 `log_hist_gen/log_session`；`LOG GET <seq>` 回历史帧，无效回 `ERR RANGE`。无线链路每 100Hz 包约丢 10~15%，主机补帧后可做到最终 CSV 0 缺口。
- `tools/log_run.py`：100Hz 二进制解码 + CRC + 参数 GET + 自动 `LOG GET` 补帧 + 去重 + CSV/摘要；支持 `--wait-ready`（F3 READY 等待，遇故障/非 F3 重发 MODE F3）、`--prep-f2`（STOP/ACK、SET、F3 recenter 到 ±27mm、MODE F2 后立即 LOG ON/START）、`--set "KV 105"`。`--wait-ready` 下 LOG ON 会等到 `OK LOG ON`/首帧再发 START。
- `tools/car.py` 单条命令（含 LOG ON/OFF 帮助，完整命令见 README，但 README 的日志段仍为旧 20Hz ASCII `D,` 描述，需更新）；`tools/prep_f3.py`（RETURN→ACK→SET/GET→MODE F3，只 arm 不再等 READY）；`tools/level_cal.py`、`tools/level_ramp.py`（TILT 水平角尝试，未完成）；`tools/track_log.py` 勿再使用。

### 3.2 起点/返程/校准命令
- `User/Control/line_loop.h`：新增 `start_straddle()`（bar 或 0x14/0x28/0x2c），用于 F3 起点 65mm/110 拍窗口；新增 `return_ready(straight_end,mm)`（仅正常 745 拍、mm 1230~1400，FAIL=0/1 可返程），`main.c` 在正常 745 拍结束置 `straight_end`。RETURN F3 仍拒绝超时/丢帧/丢线/故障/非静止/在停车条上。同步了 `sim/model.js`、`sim/line_bench.c` 并加断言。
- `Core/Src/remote.inc` 新增校准命令（仅 F1 IDLE 静止、平衡暂停时允许）：
  - `TILT <cdeg>`：暂停平衡、确认步进使能、设 F2/F3 demo 速度 10rpm/acc0、直接发送绝对角度（cdeg，范围 -4500..2993），回复 `OK TILT=<cdeg>`。
  - `SHAFT`：仅 F1 IDLE + 静止 + 平衡暂停，读取驱动器编码器实际角度，回复 `OK SHAFT=<cdeg>`；已修复 `StepMotor_ReadPosition` 校验帧头/固定校验 0x6B/高字节=0、清 ORE/flush DR、3 次重试。
- F3 静止 breakaway 上限提高：trim 最大 8°、release_ramp 最大 10°；`still` 判据改为基于 5 帧原始范围（详见第 4 节当前工作区），用于解决部分位置卡死无法回中/READY；F3 行驶中另有 `mtrim` 4.5° 破静摩擦（remote11 加入）。

### 3.3 构建/烧录/归档
- `cmake --build build --target balance.elf sim` 通过（`sim/bench.c`、`bench_f2.c`、`line_bench.c` 等）；`build/` 被忽略，`26H/.gitignore` 还排除了 `/tools/__pycache__/`、`/pre-desk-*.bin`、`/sim.zip`。
- Git 已推送：`310cb53`（26H 双控/串口100Hz日志与F2/F3调参归档，含旧参考目录删除）、`ee2c306`（恢复F2固件原有保护限幅，±6cm/8s仅作为评测判据）。推送需要 `git -c http.sslBackend=schannel push origin main`（默认 SSL 证书错误）。工作区当前未提交 remote22 改动（见第 2 节）。
- 已保存镜像（均在 `build/`，被 gitignore）：`remote1.bin`…`remote22.bin/elf/hex`（remote22 未实车确认），`cal-before-f1-2.bin`（校准区备份 0x0807F000 256B），`prog.bin`（44B RAM stub）。
- 烧录方法：`build/flashremoteN.py` / `build/flash_recover21.py`（基于 RAM stub 擦除扇区 0~3 = 64KB 并写图，保留扇区 7=0x0807F000；写前后校验校准区+镜像；写后 `reset_and_halt(); resume()`）。

## 4. 关键发现与当前源码要点
### 4.1 实车主要难点：强静摩擦/位置涩点 + 摄像头质心噪声
- 实测轨道存在明显涩点/阻力：多处位置从静止启动需约 **8~13°** 倾角；TILT 开环试验中 `-250cdeg` 不动、`-400cdeg` 向负滚；`+300cdeg` 不动、`+500/+600cdeg` 向正滚；`+1500cdeg` 从 X=400 很快滚到 +11cm 端。静止回中/回中 READY 常卡在 x≈-5mm（raw≈401-406）或其它位置。
- 摄像头 `rawx` 存在约 ±4~5px（~1.4~1.7mm）跳变；原有速度估计在静止时会出现 +8mm/s 左右的偏置，导致 `BallBalance_Settled(tol=5mm)` 的速度门限（±6mm/s）判不过、F3 READY/quiet 受影响。各代 `still` 处理都围绕此问题。
- 原 `ball_loop.h` 模型系数 `-2.30*BAL_SIGN*(motor+...)`（2.30cm/s²/deg = 23mm/s²/deg）明显小于实车观测（F3/F2 数据显示约 60~100mm/s²/deg 量级，且 ball 在局部涩点会突然停止/脱出），observer replay 与真实响应有偏差；这是极限环/过冲的重要来源之一。
- 旧用户手动水平 `BAL_LEVEL=-1.1206°` 有可能接近真实但未精确标定；`TILT -112` 时实际 `SHAFT≈-116~-104cdeg`（读数有 ±0.1° 级波动），球可在 -112 附近静止；简单 breakaway 法受位置/涩点/噪声干扰，**未得到可确认的精确水平角**。接手若重做：建议用 TILT/SHAFT + 双向动态滚动拟合/多位置重复，并保留旧值为默认保底。

### 4.2 F2 现状（按用户标准均未通过）
- F2 评测只看主机记录：全程小球不越过 ±6cm、从 START 到完成“回中→+5cm 稳1s→−5cm 保持”总时间 ≤8s；固件原有保护未改（F2 `travel_limit=75mm`，`g_run_limit=0`，`demo_tick` 在 800 拍仅置 `late=1`，`BAL_DEMO_TOLERANCE 0.5cm=5mm`，`stable_ticks` 要求 center 21 拍、+5cm 101 拍、-5cm 21 拍）。
- 实车记录（`build/f2-*.csv`，均为 100Hz 补帧后）：
  - `f2-baseline2.csv`（最早）：中心阶段卡在 x≈-5.2mm（raw 403）约 9.7s 未动，未发 +5cm。
  - `f2-r14-default.csv`：中心在 1.91s 过；+50cm 到 +44~+46 附近反复；未完成。
  - `f2-r15-default.csv`（**F2 当前相对最好的一版**）：中心 1.37s 完成；+5cm 保持完成、6.31s 切 -5cm；随后向 -5cm 时速度到 101.9mm/s → `FAULT=2` 于约 7.0s 结束；FAIL=1。问题集中在长距离回程超速/未刹住。
  - `f2-r16-default.csv`：中心 2.75s；中途多处涩点停顿、反复过冲；8.28s 时 x>75mm 触发 FAULT=2。
  - `f2-r17-default.csv`：中心 2.34s；+5cm 附近震荡未稳；9s 未完成，peak_v 80.8mm/s。
  - `f2-r20-default.csv`：中心 0.77s 很快；+5cm 球在 +32~+68mm 振荡不收敛；9.48s 仍未完成。
  - `f2-r21-default.csv`：中心 0.22s；+5cm 在 +33~+59mm 振荡；9.5s 仍未完成。
  - `f2-r21-s1500.csv`（remote21 + `SET SLEW 1500`，**最接近完成**）：中心 1.50s 过（target+50 at 1.74s）；+5cm 保持完成（target -50 at 5.46s）；-5cm 阶段球在 6.3s 过中后滑行，8.1s 卡在 -39.6mm，脱涩后 8.7s 冲到 -59.5mm（range -59.5~+52.4），9.3s 回到 -43.7mm，9.47s x=-47.2 还在 RUN 未判稳；peak_v=108.2mm/s；**总时间 >8s，判失败**（且已贴近 ±6cm 边线）。
- F2 当前参数：`tune` 的 KP/KV/SLEW 已被接入 F2（`main.c` F2 启动前 `BallBalance_Tune(tuning)`；`ball_loop.h` 用 `pk=.001*kp`、`vk=.001*kv`，demo1 的 slew 由 SLEW 控制）；BIAS 目前只在 `s->moving` 时叠加，F2 静止不生效；FF 不参与 F2 静止。

### 4.3 当前工作区源码（remote22，未实车验证）
- `User/Task/ball_loop.h` 的 F2 专用分支 `if(s->demo==1 && !s->moving)`：
  - `vd=bound(-2.0f*e,32.f)`、`base=bound(.28f*(vd-s->v),12.f)`；
  - 破静摩擦 `mtrim`：仅 `still` 且 `|e|>5mm` 时以 0.35°/10ms 增长，上限 13°；运动时快速清零/衰减；`e` 在 ±5mm 且 `av<10mm/s` 时保持水平并清 `mtrim`；
  - F2 demo 步进速度 60rpm（`ball_balance.c` `g_step_motor.speed=demo ? (demo==1?60:10) : BAL_MOTOR_SPEED`）；F2 slew = `0.002f*tune.slew` 限 0.40~2.5°/tick（默认 SLEW900→1.8°/tick=180°/s，电机 60rpm=360°/s）。
  - `still` 判据：`samples<5 || high-low>2.1f || |x-anchor|>1.5f` 退出；5 帧 `high-low<1.8f` 进入（进入时 anchor=(high+low)/2），并保留 demo==2 的零位均值特判。
- 关键警示：remote16 之后的自定义 F2 + 提高 breakaway/放宽 still/提速电机/放大 slew 多变量叠加，默认参数下反而比 remote15 更振荡。不要直接把这些当成已验证改进。

### 4.4 F3 现状（历史最好仍未 ±5mm）
- F3 行驶控制（`s->moving` 分支）仍用 tune KP/KV/FF/SLEW/BIAS；远端 100Hz 日志验证过：`tune-r11-...` 等。
- 历史最佳（remote8 时代，`build/tune-slew550-b-100.csv`）：`KP 240 / KV 105 / FF 700 / SLEW 550 / BIAS -100`，7.45s/1326mm，峰值误差 7.1mm、平均 2.9mm，范围 [-7.1,+3.9]，FAIL=1（`forward≈1164<1200` 判据未过；`straight_passed` 不能放宽）。
- 其他尝试：KP340 更差（peak15.3）；KV150/180 更差/不稳；KP280/KV105/SLEW550/BIAS-20 变差（peak10.3~12.7，均 FAIL）；SLEW 420/500/600/900 均未超过 550；observer 噪声滤波（remote9）曾使 F3 变差到 peak19.1/mean10.5，已在 remote10 回退；`SLEW=900` 超过 F3 demo 10rpm=60°/s 能力导致相位滞后。F3 当前未达 ±5mm。
- F3 的 `forward<1200` 与 yaw/curve 判据问题独立存在，不能放宽容差冒充通过。
- F3 中间还加入过 `mtrim` 行驶破静摩擦（remote11，4.5°）；未证明对 ±5mm 有决定性改善；remote15 之后的改动主要针对 F2/still，可能间接影响 F3 静止 READY。

## 5. 试过但失败/回退的路（避免重踩）
1. **把 F2 ±6cm/8s 写死进固件**：误加 `travel_limit=60mm`、`g_run_limit=DUAL_TIMEOUT_8S`，后按用户明确要求回退（`ee2c306`）。
2. **F2 自定义速度环+13°大 breakaway+快 slew 默认参数**：remote16/17/20/21 默认测试振荡/不收敛；remote21+SLEW1500 最接近但 >8s 且冲至 -59.5mm。remote15 的“原 F2 逻辑 + still 修复 + F2 破静摩擦扩展”相对最稳，可作为后续 baseline。
3. **F3 行驶中大幅观察滤波**（remote9）：过度限制残差/速度后 F3 反而 peak19.1mm，已回退。
4. **把 breakaway 补偿带入 F3 启动**（旧记录 F3-7 +9°）：峰偏 28.4mm；匀速前馈为 0 不等于静止。
5. **OBS/SLEW 过高**：F3 SLEW 900 超过 demo 10rpm=60°/s 能力；F2 电机/惯量同样需匹配。
6. **水平角 TILT 二分/斜坡**：受位置涩点、摄像头噪声、球多次停机影响，`tools/level_ramp.py` 正方向斜坡出现“+900cdeg 仍不滚（球被留在负端/陷阱）”等异常，未得到可信的精确 BAL_LEVEL；不要拿未完成结果直接覆盖 -1.1206°。
7. **pyocd 同进程连续重试**：无线 DAP 在 `Probe error during disconnect / expected DAP_SWJ_SEQUENCE` 后 HID 会锁成 `RuntimeError already open`，后续同进程/跨进程都可能失败，需重新插拔 USB 接收器（必要时给车上探针重新上电）。反复重试更糟。
8. **README/上机测试 的旧 20Hz ASCII `D,` 日志说明未更新**，仍写 `D,` 28 列；实际已是 41B/100Hz + `LOG GET`。sim 网页/JS 与最新固件一致性也未验证。

## 6. 环境与操作须知
- Windows PowerShell，STM32F411CEU6，Python + pyserial；在 26H/ 执行 `python tools/car.py STATUS`/交互，COM8 115200 8N1，逐条等回复；无线 CMSIS-DAP（Horco，VID EF1A:74E5，S/N 5436060032）的虚拟 COM8 与 pyocd 共用无线链路，丢包/断链时先查 STATUS，不要连续重试。
- 现场基础尺寸：根目录 `1.jpg~4.jpg`；`26h.jpg` 路形、`24h.jpg` 尺寸。线宽 18mm、停车条 50×18mm、探头距 15mm、前置 200mm；轮径 68mm、轮距 173mm、高速轴 500线×4×28=56000/轮圈。车头为球正向，后轴 -12cm，球径 10mm。`BAL_LEVEL=-1.1206°`、限位 -45/+29.925°（用户已取消早期 ±20° 小限幅）。相机零点 n0≈419.0365px，+5cm n1≈567.0152px，-5cm n2≈267.6749px，约 0.338mm/px；X=65535 表示无球。
- 烧录/调试：仅静止且不在运动/平衡中操作；`build/flash_recover21.py` 等是 RAM stub 单次完整流程（已校验校准扇区 0x0807F000 必须不变）；优先用 hidapi 单次尝试，进程退出释放句柄；若 `already open`/COM8 无响应，重新插拔接收器。需要 push 时用 `git -c http.sslBackend=schannel push origin main`。
- 工作区：`build/` 被忽略；`26H/tools/__pycache__`、`pre-desk-*.bin`、`sim.zip` 已加入 26H/.gitignore；当前有未提交 remote22 改动（见第 2 节）。

## 7. 下一步建议（接手者）
1. **先只读确认链路与固件版本**：`python tools/car.py STATUS; python tools/car.py GET; python tools/car.py PING`；不要立刻发车/烧录。确认板上是 remote21 还是 remote22（可用行为差异或单次只读 flash 校验），必要时重插 USB 接收器；记录轮速必须为 0。
2. **F2 建议回到较稳 baseline 再单变量调**：可用 remote15（`build/remote15.bin` 60900B）或当前 git HEAD `ee2c306`（remote20）对照。先用 `tools/log_run.py --prep-f2 --out build/f2-xxx.csv --timeout 9.5 --tail 0.5 START F2` 复现记录；每次只改一个变量/局部逻辑，按用户标准判断：全程不越 ±6cm、总时间 ≤8s、中心/+5cm 1s/-5cm 保持都满足。优先解决 remote15 去 -5cm 长行程速度超限与脱涩后过冲，而不是继续加高 breakaway/提速电机。
3. **不要重新把 ±6cm/8s 写死进固件**；判负在主机侧做。
4. F2 达标后再做 F3：用户说 F3 只需调前馈（FF/SLEW/BIAS 等一次只动一项），目标全程 ±5mm；不要放宽 `straight_passed` 的 forward/yaw/curve 判据。
5. 最后再验证 F4/F5，更新 README.md/上机测试.md 到 41B/100Hz 协议与工具用法；若做水平角标定，保留 `BAL_LEVEL=-1.1206°` 保底并双向确认后再改。

## 8. 待用户确认的问题
- F2 的“±6cm”按球绝对位置还是相对目标位置判断（当前记录按球位置/误差都远大于 ±5mm，需用户明确评测口径）。
- 是否要断电保存参数（目前仅 RAM，重启丢失）；是否要继续 F2/F3（用户已说本轮不用再调）。
- 水平角重新标定是否需要；旧 `BAL_LEVEL=-1.1206°` 是否保持作为最终值。

## 9. 仓库与环境路径速查
- 本交接路径：`F:\竞赛考研\电赛备赛资料\26h\HANDOFF.md`；工程目录：`F:\竞赛考研\电赛备赛资料\26h\26H`。
- Git：`origin https://github.com/SHIKE888/26h.git`，分支 `main`；已推送 `310cb53`、`ee2c306`；推送到 origin 时如遇 SSL 证书错误用 `git -c http.sslBackend=schannel push origin main`。
- 关键文件：`Core/Src/main.c`（状态机/F3/日志捕获/F2 启动）、`Core/Src/remote.inc`（串口命令/日志帧/TILT/SHAFT/RETURN）、`User/Control/line_loop.h`（start_straddle/return_ready/循迹）、`User/Task/ball_loop.h`（球控制/observer/breakaway）、`User/Task/ball_balance.c`（F3/F2 速度/FAULT）、`tools/log_run.py`、`tools/car.py`、`tools/prep_f3.py`、`sim/`、`build/`（镜像与调参 CSV）。

## 10. 不要做的事
不碰球、不让用户例行搬车、不恢复周期遥测或并开 `tools/track_log.py`。不在桌面/位置未知/有人搬车/球运动/平衡中发车、复位或烧录；超时先查状态，断串口不会停车，保留实体急停。不照搬旧 SWD 地址写内存、不动校准区 0x0807F000、不放宽保护或判据冒充通过、不覆盖既有改动。不要不经用户确认连续烧录/重试 pyocd；不要重新加入 F2 ±60mm/8s 固件硬限幅；不要把未验证的 remote22/自定义 F2 默认参数当成已验证改进步。
