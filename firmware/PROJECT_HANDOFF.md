# 项目交接文档 (PROJECT_HANDOFF.md) — 丝路循迹避障小车 v3.2（激光测距 + 2S/6V 稳压适配版）

## 1. 项目概述与当前状态

本项目为华南理工大学工程创新训练中心 2026 年分散实训《重走古丝路·自动循迹避障小车》的完整嵌入式控制固件。硬件方案从早期双路 HC-SR04 升级为**三路 VL53L0X 激光 ToF（带 Ø7×24mm 遮光筒、上仰 5°）+ PB0 电池电压采样**，并在最新硬件方案（《寻迹避障小车（两节电池版）部件接线与安装孔位表.docx》与实购清单）中定型为 **2S 7.4V 锂电（30kΩ/15kΩ 3.0× 分压）+ LM2596 6.0V 电机稳压 VM + Ø68mm 驱动轮 + 磁编码器 TT 电机 + 五路数字灰度模块 + APM32/STM32 核心板**。固件已完成 **v3.0 全面重构 → v3.1 二次审查 → v3.1.2 第三轮加固 → v3.2 新版硬件全面适配**。

## 2. 技术栈与运行环境

- **MCU**：STM32F103C8T6 / 兼容片 APM32F103CBT6（ARM Cortex-M3，72MHz，64KB+/20KB RAM）
- **构建平台**：PlatformIO Core `6.2.0`（通过 `uv tool install platformio` 安装于 `C:\Users\hiayon\.local\bin`，已加入 PATH）
- **平台与工具链**：`ststm32@20.0.0`、`framework-arduinoststm32@4.30000.0 (3.0.0)`、`toolchain-gccarmnoneeabi@1.120301.0 (12.3.1)`
- **精简依赖**：仅 `olikraus/U8g2@2.36.18` 与 `pololu/VL53L0X@1.3.1`（已移除全部 Adafruit 生态，MPU6050 改为 90 行原生寄存器直读）
- **烧录器**：ST-Link V2（SWD：`PA13 / PA14`；`platformio.ini` 已内置 `[env:bluepill_clone]`，若实机兼容片报 `UNEXPECTED idcode`，执行 `一键编译烧录.ps1 -Clone` 或 `pio run -e bluepill_clone -t upload`）
- **实机工具链编译验证结果（2026-11-27 v3.2 实测前终检版已通过 ✅）**：
  - 编译命令：`pio run -d "d:\文件文档\工程实训\分散实训\firmware"`（**项目自身源码 0 Error、0 Warning**；唯一警告来自 VL53L0X 第三方库头文件的 `boolean` 弃用提示，与项目源码无关）
  - **RAM 占用**：`15.2%`（`3,116 / 20,480 bytes`）
  - **Flash 占用**：`80.2%`（`52,580 / 65,536 bytes`，余量 13.0KB）
  - **关键 Windows 构建防坑**：已在 `platformio.ini` 配置 `[platformio] build_dir = ${sysenv.LOCALAPPDATA}/pio_builds/silk_road_car`，规避 Windows 下 `arm-none-eabi-ld` 无法打开含中文路径 `firmware.map` 的链接器报错。

## 3. 目录与模块职责

```text
分散实训/firmware/
├── platformio.ini              # PlatformIO 配置 (-Os, U8g2 + Pololu VL53L0X)
├── README.md                   # 用户与调车手册
├── PROJECT_HANDOFF.md          # 本文档
├── include/
│   ├── bsp_pins.h              # 引脚映射 + 全局物理常数 (轮距166mm/6V安全限幅/分压比)
│   ├── bsp.h                   # BSP 统一初始化与非阻塞后台轮询入口
│   ├── bsp_motor.h             # TB6612 20kHz 静音 PWM + 电池前馈补偿 + 短路抱死
│   ├── bsp_encoder.h           # TIM1 + TIM3 部分重映射 + AFIO 原子重映射 + 单一真源32位累计
│   ├── bsp_tracker.h           # 5 路 TCRT5000 浮空输入 (FT 5V 兼容) 与极性翻转
│   ├── bsp_tof.h               # I2C 总线死锁恢复 + 3×VL53L0X XSHUT 动态改址与非阻塞中值滤波
│   ├── bsp_battery.h           # PB0 12-bit ADC 电池电压滑动滤波与欠压告警
│   ├── bsp_beep_key.h          # K1/K2/K3 非破坏性长短按事件 + PB9 防溢出非阻塞蜂鸣器
│   ├── app.h                   # 上层应用统一入口
│   ├── app_mpu6050.h           # 90 行极简 GYRO_Z 寄存器直读 + 编码器 166mm 轮距航向降级
│   ├── app_pid.h               # 5 路加权循迹 PID + SAFE/FAST 双档 + 可选内环编码器闭环
│   ├── app_obstacle.h          # 三路激光四段式梯形避障 FSM (全状态带超时与内侧动态扩距)
│   ├── app_brake.h             # 绕障期间挂起 + 编码器零反弹安全反推 + TB6612 短路抱死
│   └── app_ui.h                # OLED 定点整数渲染 (无 %f 空白、无悬垂指针、128px 无截断)
└── src/
    ├── main.cpp                # 严禁开启 USART1(PA9) + 严格 100Hz 调度 + Mode0/Mode1 状态机
    └── *.cpp                   # 各模块实现
```

## 4. 关键修复与架构决策记录（v2.0 → v3.1.2 审计清单）

1. **移除 `Serial.begin()`**：彻底解决 `USART1_TX (PA9)` 与左编码器 `TIM1_CH2 (PA9)` 硬件冲突。
2. **原子写入 `AFIO->MAPR` (`bsp_afio_apply_remaps`)**：避免 STM32F1 只写位 `SWJ_CFG` 被二次读改写清零而重新开启 JTAG（会杀死 `PB3/PA15/PB4`）。
3. **单一真源编码器架构**：`bsp_encoder_update()` 仅维护 32 位 `total`，各上层模块自行保存 `total` 快照做差，根治多消费者互吞 `delta` 归零问题。
4. **真非阻塞三路激光驱动**：轮询 `VL53L0X::RESULT_INTERRUPT_STATUS`，配合 60~600mm 遮光筒过滤窗与 3 点中值滤波，零延迟检出且无阻塞抖动；上电前自带 9 脉冲 `bsp_i2c_bus_recover()`。
5. **修复避障算法多项 Bug**：修正 `drive_heading_hold` 负反馈符号、真新帧序号防抖确认、升级为 4 段式梯形绕障 + 内侧 ToF 动态扩展纵深，且每状态均有硬超时防死锁。
6. **修复 OLED 与刹车隐患**：全面移除 `snprintf("%f")` 改用定点整数、固定 `char state_str[16]` 消除悬垂指针、避障/急刹期间暂停 I2C 刷屏、终点急刹采用编码器监测轮速归零即切短路抱死防止倒车反弹与 TT 齿轮打齿。
7. **v3.1 二次深度物理/实操审查加固**：
   - **车头 182mm 长悬臂回线几何补偿**：`SEARCH_LINE` 外侧探头触线后继续前探 55mm 让后轮轴跨近黑线，配合 `ALIGN_LINE` 见线即切慢速闭环 PID 吸附与 `app_pid_seed_last_error()` 方向记忆，防止原地旋转把车头甩出黑线；
   - **3 秒发车倒计时静止陀螺仪二次零偏校准**：在按下 K1 后 800ms（手指离开、车身在起跑线彻底静止时）自动重校 `MPU6050` 零偏，彻底消除开机手扶拨开关带来的航向持续漂移；
   - **避障阶段切换 60ms 短刹停稳窗口 + 跨通道异步防催熟 + I2C `last_status` 校验**：彻底消除广告布惯性打滑与异步激光伪确认。
8. **v3.1.1 → v3.1.2 第三轮实车级加固（2026-11-22，外评审意见逐条核实后实施）**：
   - **v3.1.1（上午）：编码器计数通道未使能修复**：`bsp_encoder.cpp` 中 TIM1/TIM3 的 `CCER` 原为 0，缺 `CC1E|CC2E`——按 RM0008 与 ST 官方 HAL/StdPeriph 约定，编码器接口模式必须使能两个输入通道才计数。该缺陷编译期零警告、台架不转车轮无法暴露，实车会导致里程/速度/航向备援/避障距离/刹车布防**整体失效**。已补两行使能位；同轮修复 **E-STOP 误回菜单**（急停后等待 K3 完全松开并丢弃释放事件，仅 K1 解锁，防止松键 CLICK 把短路抱死释放成滑行）与 **编码器停滞兜底**（里程 0.02m 增量追踪 + 2.5s 停滞判定）。
   - **v3.1.2（下午）：RUNNING 全程暂停 OLED 刷屏**（`main.cpp`）：原巡航期 400ms 一次的 1KB `sendBuffer` 阻塞 ~25ms，会把终点刹车 CONFIRM 第二帧检查从 +10ms 推迟到 +35ms——终点线仅 20mm 宽、0.65m/s 下压线仅 ~31ms，FAST 档一旦撞上刷新周期即冲线不停（20 分停止分归零，单轮概率约 6%，三轮约 17%）。现遥测仍每 10ms 同步，FINISH/E-STOP 切页时 force render 一次性刷屏。
   - **v3.1.2：侧向触发 230→180mm**（`app_obstacle.cpp`）：按光束几何（传感器偏置约 ±31mm + 25° 光轴 + 16° 视场）换算，230mm 触发窗覆盖离黑线中心 ~120-140mm 的物体——与主办方必须为 250mm 宽车预留的赛段完成标识净空（≥130mm）重叠，存在骆驼标识/终点光电门误触发→避障接管→挂起终点刹车→冲线不停的连锁丢分链。180mm 对应 ~120-133mm，既排除标识误触发，又保留超出车体半宽（96mm）约 25~30mm 刮擦裕量；正前 260mm 不变，贴线真实障碍由正前光束兜底。**明确否决外审建议“s_cleared_count≥4 锁死避障”**：误触发与真避障同样计数，4 个标识先把计数烧满会让后续真障碍全部不触发（最坏丢 20 分变丢 40 分）。
   - **v3.1.2：刹车布防时间兜底改无条件、12s→10s**（`app_brake.cpp`）：原 `time_ok` 要求编码器“从未动过”，单侧编码器掉线时里程仍半速增长，`dist_ok` 与停滞判定会同时失效、刹车永不布防。现无条件 10s 兜底（10s 时车早已驶离起始线，赛道中途不存在其他 500mm 横线，提前布防无副作用）；`enc_alive` 保留用于反接阶段编码器可信度判断。
   - **v3.1.2：MPU6050 运行中掉线自动降级与恢复**（`app_mpu6050.cpp`）：原 `s_mpu_online` 只在开机定一次，运行中 I2C 连续失败会永远返回冻结航向、绕障死转至超时。现连续 5 次读失败（50ms@100Hz）自动切编码器航向（硬件计数器持续推算，始终可用）；切换瞬间把编码器航向基准**无缝对齐**到掉线前最后一帧陀螺值——轮胎打滑会让两者偏差达十几度，直接切源会让避障航向闭环读到阶跃角并猛打差速；恢复路径不受影响（`reset_yaw` 把两个航向一并清零）。`app_mpu_recalibrate()` 兼做重探测恢复（每次倒计时 800ms 静止与自检页 K3 都会调用），恢复时自动重配量程寄存器（芯片复位后 FS_SEL=0 → 131 LSB/(deg/s)，不重配航向标度会错 2 倍）。
   - **v3.1.2：ToF 轮询内置 5ms 门控**（`bsp_tof.cpp`）：原 `bsp_tof_update()` 在 `loop()` 中不限流，每秒 ~4-5k 次状态寄存器轮询占约 70% I2C/CPU；现 200Hz 门控（50Hz 帧率绝不漏帧——中断标志保持到被清除），占用压到 <5%。**澄清外审误判：Pololu 库 `setTimeout(100)` 只守卫阻塞式 `readRangeContinuousMillimeters()`（本固件从未调用），与 Wire 事务阻塞无关，参数保持原值**。
   - v3.1.2 复验（含无缝接管补丁）：RAM 15.2%（3,112/20,480）、Flash 80.0%（52,436/65,536），0 Error 0 Warning。
9. **v3.2 新版硬件适配（2026-11-23，适配 2S 电池 + 6.0V 电机稳压 + 68mm 轮 + 实购清单）**：
   - **2S 电源与分压重配**（`bsp_pins.h`、`bsp_battery.cpp`、`app_ui.cpp`）：`BAT_DIVIDER_RATIO` 改为 `3.0f`（对应 30kΩ/15kΩ 分压），`BATTERY_NOMINAL_VOLTAGE_V` 改为 `7.4f`，`BATTERY_LOW_WARNING_V` 改为 `6.8f`（并修正 `app_ui.cpp` 低压告警为动态格式化 `<6.8V`，消除 `<9.9V` 永久报警；`bsp_battery_is_low()` 阈值下限微调至 `4.5f`）。
   - **6.0V 稳压电机 VM 适配**（`bsp_pins.h`、`bsp_motor.cpp`）：新增 `MOTOR_VM_IS_REGULATED_6V=1`，放开 `MOTOR_MAX_SAFE_PWM=255`（否则 6V VM 下限幅 165 仅等效 3.88V）；关闭 `ENABLE_BATTERY_COMPENSATION=0`（避免 8.4V 满电时被反比削弱 12%），同时将补偿守卫区间同步更新为 2S 的 `(5.8V, 9.0V)`。
   - **全车 PWM/PID 基准按 `11.1V → 6.0V` 等效重标**：
     - `app_pid.cpp`：SAFE `base_speed 195 / min_turn 110 / kp 52 / ki 0.30 / kd 13`；FAST `base_speed 240 / min_turn 130 / kp 62 / ki 0.34 / kd 16`；`PWM_TO_CMS` 同步调整为 `0.23f`。
     - `app_obstacle.cpp`：`turn_pwm 155 / cruise_pwm 185 / search_pwm 140`，`rotate_toward_yaw` 减速下限抬至 `100`，`drive_heading_hold` 增益与限幅调整为 `4.2f / ±75`。
     - `app_brake.cpp`：`reverse_pwm` 调整为 `-245`；`main.cpp` Mode 0 自检电机测试 PWM 调整为 `±165`。
   - **车轮尺寸与磁编码器适配**：`CAR_WHEEL_DIAMETER_MM` 改为 `68.0f`；`CAR_ENC_PULSES_PER_REV` 由占位 `390.0f` 改为蓝色塑料轴 1:48 磁编码器 TT 电机主流值 `2496.0f`（13线 × 48 × 4）。
   - **实测前终检加固（2026-11-27）**：`bsp_tof.cpp` 连续 5 次 I2C 错误自动清 `999` 防冻结；`main.cpp` 发车清 `K3` 残余事件、开机自检全在线短鸣 2 声 / 任一离线长鸣 3 声告警；`bsp_pins.h` 集中开放 5 个 `0/1` 极性反转开关；`platformio.ini` 预置 `[env:bluepill_clone]` 兼容烧录环境与 `一键编译烧录.ps1`。
   - v3.2 终检复验：RAM 15.2%（3,116/20,480）、Flash 80.2%（52,580/65,536），源码 0 Error 0 Warning。

## 5. 后续待办与接手建议 (Next Steps)

1. **接 ST-Link 一键烧录**：拿到小车与 ST-Link V2 后，运行 `一键编译烧录.ps1`（或 `pio run -d "d:\文件文档\工程实训\分散实训\firmware" -t upload`）即可离线烧录最新固件；若遇兼容片 `idcode` 不匹配，运行 `一键编译烧录.ps1 -Clone`。
2. **实物装机标定顺序**：
   - 先核对硬件电气提醒（PB5 编码器改接 3.3V 或串分压、TB6612 VCC 接 3.3V、I2C 5 口上拉、30k/15k 分压比实测、6V 稳压输出空载先调准并加 1000µF 电容、五路灰度模块 92mm 宽度安装位）；
   - 上电进 Mode 0 核验电池电压、3 路 ToF 在线状态 (`0x30/0x31/0x32`)、电机转向、**磁编码器每圈脉冲数 (`CAR_ENC_PULSES_PER_REV`)** 与五路灰度黑线极性（可长按 K3 翻转）；
   - 按实测结果微调 `app_obstacle.cpp` 中的 `trigger_side_mm (180)`、`diag_out_mm (190)`、`pass_parallel_min_mm (260)` 及 `app_pid.cpp` 的 `SAFE/FAST` 基准速度；
   - 两条 FAST 档现场核对项：①若全程实测能跑进 10s，把 `app_brake.cpp` 的 `arm_fallback_time_ms` 降至 ~7000，避免终点前才布防；②侧触发收窄到 180mm 后，FAST 下需确认斜向来障能在 2 帧确认（~40ms）+ 60ms 停稳窗口内响应而不擦障碍边缘；
   - **弯道避障观察项**：避障以触发瞬间的切线角为基准航向，若赛场实测障碍恰好落在弯道上、出现"绕出后找不到弯过去的黑线"（SEARCH_LINE 440mm 走满才超时回退），再考虑把 ALIGN_LINE 脱线分支改成前向弧线回靠——本轮评审明确不做，避免引入新调参负担。
