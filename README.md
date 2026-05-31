# 二维云台控制工程

本工程用于电赛二维云台控制。目标硬件由两个闭环步进电机组成二轴云台，云台上搭载摄像头模块识别靶子，最终实现自动瞄准靶心。当前主流程已经开始按“JY61P 安装在云台 Yaw 轴上”的正式思路做 IMU 自稳：按键启动后记录当前 Yaw 为目标角，后续由 IMU Yaw 反馈 + PID 输出 X/Yaw 电机速度，使云台保持在目标角附近。

当前代码已经从最初的“Yaw 角直接换算位置目标”实验，推进到“Yaw 目标角 + IMU 当前 Yaw + PID 输出速度命令”的闭环速度控制实验。

如果 JY61P 仍然与云台分开安装，当前 key2/key4 的表现会变成“让外置 IMU 自己保持按键时的目标角”，不再是旧版“外置 IMU 动多少，云台电机补偿多少”的调试逻辑。正式使用时，JY61P 应固定在云台 Yaw 轴结构上，只跟随 Yaw 轴运动；视觉只修改目标角，IMU 内环负责把云台稳定到该目标。

## 当前目标

1. 读取 JY61P 输出的 Roll、Pitch、Yaw，其中当前主要使用连续 Yaw。
2. 通过张大头 42 闭环步进电机的串口速度模式控制云台 Yaw 轴。
3. 将按键启动瞬间的 JY61P 连续 Yaw 记录为 `yawTargetDeg10`，用当前 IMU Yaw 作为 PID 反馈。
4. USART2 当前用于接收摄像头数据，摄像头接 PA2/PA3。
5. key4 视觉瞄准时，摄像头 X 偏差作为外环慢速修正 `yawTargetDeg10`。
6. Pitch/Y 轴暂时仍由视觉偏差直接维护绝对位置目标，后续再扩展独立反馈。

Yaw 自稳控制的目标思想为：

```c
yaw_error = yaw_target - imu_yaw_now;
yaw_speed = PID(yaw_error);
```

也就是按键启动时先锁定一个目标 Yaw，之后 IMU 作为角度反馈，MotorA 用速度模式把云台拉回目标角。当前代码中 Yaw 目标方向由 `Hardware/PID.c` 的 `YAW_TARGET_SIGN` 控制：

```c
#define YAW_TARGET_SIGN (1.0f)
```

当前实测方向为：手动向左转云台时 JY61P `Yaw` 增加，`E = T - G` 为负；手动向右转云台时 `Yaw` 减小，`E` 为正。因此当前 `YAW_TARGET_SIGN` 改为 `1.0f`：`E < 0` 时输出负速度走右向拉回，`E > 0` 时输出正速度走左向拉回。如果后续电机方向或 IMU 安装方向改变，再优先检查这里。

## 硬件与工程环境

| 项目 | 当前信息 |
| --- | --- |
| 主控 | STM32F103RC，Cortex-M3 |
| 工程 | Keil uVision / MDK-ARM 工程，入口为 `Project.uvprojx` |
| Target | `Target 1` |
| 库 | STM32F10x 标准外设库 |
| IMU | 维特智能 JY61P，通过 UART4 读取角度包 |
| 电机 | 张大头 42 闭环步进电机，通过 USART1 串口协议控制 |
| X 轴电机 | 地址 `1`，代码中对应 `MotorA` / `ECG_X_MOTOR` |
| Y 轴电机 | 地址 `2`，代码中对应 `MotorB` / `ECG_Y_MOTOR` |
| 摄像头 | 通过 USART2 PA2/PA3 接收靶心偏差数据 |
| 当前输出 | `Objects/Project.axf` |
| 最近构建记录 | `Objects/Project.build_log.htm`，最近一次命令行构建为 0 Error，0 Warning |

最近构建日志记录：

```text
Program Size: Code=9512 RO-data=1944 RW-data=148 ZI-data=1244
".\Objects\Project.axf" - 0 Error(s), 0 Warning(s).
```

## 串口与引脚

| 功能 | 外设 | 引脚 | 波特率 | 代码位置 |
| --- | --- | --- | --- | --- |
| 电机控制 | USART1 | PA9 TX，PA10 RX | 115200 | `Hardware/Serial.c`，`U1_Serial_Init()` |
| 摄像头数据 | USART2 | PA2 TX，PA3 RX | 115200 | `Hardware/Serial.c`，`U2_Serial_Init()` |
| 预留串口 | USART3 | PB10 TX，PB11 RX | 115000 | `Hardware/Serial.c`，`U3_Serial_Init()`；当前主流程不初始化 |
| JY61P IMU | UART4 | PC10 TX，PC11 RX | 230400 | `Hardware/Serial.c`，`U4_Serial_Init()` |
| 预留串口 | UART5 | PC12 TX，PD2 RX | 57600 | `Hardware/Serial.c`，`U5_Serial_Init()` |
| 按键 | GPIOC | PC5、PC6、PC8、PC9 | - | `Hardware/Key.c` |
| LED | GPIOC | PC7、PC13 | - | `Hardware/LED.c` |
| OLED | GPIO | 见 `Hardware/OLED.c` | - | `Hardware/OLED.c` |
| 电机方向输入 | GPIOC | PC0、PC1、PC2、PC3、PC4 | - | `Hardware/Motor.c`，`DIR_Init()` |

## 目录说明

| 路径 | 说明 |
| --- | --- |
| `User/main.c` | 当前主程序入口，初始化 USART1/USART2/UART4、TIM4、方向输入、OLED、按键和 PID，并执行 Yaw 速度闭环控制 |
| `Hardware/jy61p.c/.h` | JY61P 角度包解析，当前解析 `0x55 0x53` 角度帧并更新 `Roll`、`Pitch`、连续 `Yaw` |
| `Hardware/Motor.c/.h` | 张大头 EMM V5.0 闭环步进电机串口协议封装，包含速度模式、位置模式、参数读取、实时位置解析和多机同步运动 |
| `Hardware/Serial.c/.h` | USART1/2/3、UART4/5 初始化、发送、接收中断，以及 JY61P 置零命令 |
| `Hardware/PID.c/.h` | PID 模块；当前 key2 定点稳向使用 `Yaw_HoldSpeedPID()`，key4 视觉追踪使用 `Yaw_TrackSpeedPID()` 输出速度命令 |
| `Hardware/OLED.c/.h` | OLED 显示驱动；当前主循环低频显示 Yaw 控制信息 |
| `Hardware/Key.c/.h` | 按键读取 |
| `Hardware/Encoder.c/.h` | 编码器模块，当前云台主流程尚未使用 |
| `System/Timer.c/.h` | TIM4 定时中断；当前用于 10 ms 控制节拍 |
| `System/Delay.c/.h` | 阻塞延时 |
| `Library` | STM32F10x 标准外设库源码 |
| `Start` | 启动文件、CMSIS 和系统时钟文件 |
| `Objects` / `Listings` | Keil 编译输出目录 |

## 当前主流程

`User/main.c` 当前流程：

1. 初始化 `U1_Serial_Init()`：USART1 用于电机命令发送和电机回包接收。
2. 初始化 `U2_Serial_Init()`：USART2 用于接收摄像头数据，硬件引脚为 PA2/PA3。
3. 初始化 `U4_Serial_Init()`：UART4 用于接收 JY61P 角度数据。
4. 初始化 `Timer4_Init()`、`DIR_Init()`、OLED、按键、基础 PID 和 Yaw PID。
5. 延时 1 秒。
6. 调用 `Serial_JY61P_Zero_Yaw()` 对 JY61P 航向角置零，并同步清零软件连续 Yaw。
7. 上电后默认不启动 Yaw 稳向，等待按键选择任务。
8. `key=1` 启动任务一画心电图，并关闭 Yaw 稳向输出。
9. `key=2` 启动或恢复 Yaw 自稳，并把当前 JY61P Yaw 记录为目标角。
10. `key=4` 启动视觉瞄准 + IMU 自稳：X 偏差慢速修改 `yawTargetDeg10`，IMU 内环追踪该目标；Y 轴维护一个绝对位置目标并限制在零点上下 `10°` 内。
11. 主循环每 `5 ms` 运行一次。
12. `TIM4_IRQHandler()` 每 `10 ms` 置位 `Control_Flag`，主循环看到标志后执行一次 Yaw 闭环控制。
13. Yaw 稳向使能后，控制周期内用目标 Yaw 和当前 IMU Yaw 得到速度命令；key2 定点稳向调用 `Yaw_HoldSpeedPID(yawTargetDeg10, Yaw)`，key4 视觉追踪调用 `Yaw_TrackSpeedPID(yawTargetDeg10, Yaw)`。
14. 调用 `Yaw_SpeedControl(yawSpeed)`，最终发送：

```c
Emm_V5_Vel_Control(MotorA, dir, vel, YAW_SPEED_ACC, 0);
```

15. OLED 每 `100 ms` 刷新一次，当前显示调试状态页：模式编号、摄像头 `updated`、USART2 原始接收字节计数、摄像头 X/Y 偏差、当前 JY61P Yaw、Yaw 目标角、Yaw 误差和 X/Yaw PID 速度。

## Yaw 速度闭环现状

当前主流程不再直接调用位置模式的 `Motor_Move(yawStep, 0, 100, 100)`。旧的位置模式函数还保留在 `User/main.c`，用于后续测试或回退，但不是当前 Yaw 主控制链路。

当前 key2/key4 已切换到 IMU 安装在 Yaw 轴上的自稳逻辑。按键启动瞬间会把当前连续 Yaw 记录为 `yawTargetDeg10`，之后 IMU 的当前 `Yaw` 作为反馈，PID 输出 MotorA 的速度命令。

当前 Yaw 控制链路为：

```text
yawTargetDeg10
  -> 与 JY61P 连续 Yaw 比较
  -> key2: Yaw_HoldSpeedPID() / key4: Yaw_TrackSpeedPID() 计算速度
  -> Emm_V5_Vel_Control() 发送速度模式命令
```

核心参数在 `Hardware/PID.c`：

| 参数 | 当前值 | 含义 |
| --- | --- | --- |
| `YAW_TARGET_SIGN` | `1.0f` | Yaw 误差方向；当前实测左转 Yaw 增大、右转 Yaw 减小 |
| `YAW_PID_STOP_DEADBAND_DEG` | `0.8f` | 停机死区；误差进入 ±0.8° 后直接输出 0，并清掉上一次误差 |
| `YAW_PID_START_DEADBAND_DEG` | `1.5f` | 重新启动阈值；停住后误差必须超过 ±1.5° 才重新启动 Yaw PID |
| `YAW_TRACK_DEADBAND_DEG` | `0.3f` | key4 视觉追踪 PID 死区；误差进入该范围时 PID 内环输出 0 |
| `YAW_SPEED_MIN_RPM` | `0` | 当前不再强制最小非零速度，避免接近目标角时被最小速度推着来回抖 |
| `YAW_SPEED_MAX_RPM` | `10` | key2 定点稳向 PID 内部最大速度限幅 |
| `YAW_TRACK_SPEED_MIN_RPM` | `0` | key4 不再强制最小非零速度，避免过零后继续被 1 RPM 推过头 |
| `YAW_TRACK_SPEED_MAX_RPM` | `50` | key4 追踪模式 PID 内部最大速度限幅 |
| `YAW_HOLD_SAFE_MAX_SPEED` | `20` | key2 发给电机前的二次速度限幅 |
| `YAW_TRACK_SAFE_MAX_SPEED` | `50` | key4 发给电机前的二次速度限幅，PID、前馈和持续误差增速相加后仍受该值限制 |
| `YAW_HARD_LIMIT_DEG10` | `800` | 当前 Yaw 超过启动中心 ±80° 后立即停机并退出自稳 |
| `jy61p.p` | `3.00f` | Yaw PID 比例项；当前用于提高自稳响应 |
| `jy61p.i` | `0.0f` | Yaw PID 积分项 |
| `jy61p.d` | `0.4f` | Yaw PID 微分项 |
| `YAW_SPEED_ACC` | `0` | 速度模式加速度；`0` 表示不使用加速度限制 |

当前 key2 实测在 `G` 约 1° 附近容易抖动，OLED 上 `E` 约 `±5`。这里的 `E` 单位是 `0.1°`，所以 `±5` 实际约等于 `±0.5°`；该误差已经很接近目标角。为避免小误差内反复启停，当前 Yaw PID 使用停止/启动双阈值：进入 ±0.8° 就停车，停车后要超过 ±1.5° 才再次输出速度。
key4 视觉追踪和 key2 定点稳向已经分开：key4 不再套用 ±0.8°/±1.5° 的大滞回，而是使用 ±0.3° 追踪死区。前一版曾用更小死区和最小 1 RPM，实测会在靶心左右徘徊，因此当前取消 key4 最小强制速度。

当前速度方向在 `Yaw_SpeedControl()` 中根据 PID 输出正负决定：

```c
speed >= 0: dir = 0
speed <  0: dir = 1
```

旧的 `Yaw_SpeedPID(yawDeg, motorAngle10)` 仍保留在 `Hardware/PID.c/.h` 中，便于回退到“外置 IMU + 电机位置反馈”的实验逻辑；当前主循环 key2 使用 `Yaw_HoldSpeedPID(yawTargetDeg10, Yaw)`，key4 使用 `Yaw_TrackSpeedPID(yawTargetDeg10, Yaw)`。为了避免方向符号未确认时再次转飞，当前主循环还会用 `Yaw_IsOutsideLimit()` 做实际 Yaw 硬限幅，用 `Yaw_LimitSpeed()` 做输出速度二次限幅。

## 视觉外环 + IMU 内环

正式上机时，JY61P 计划固定在云台 Yaw 轴结构上，只跟随 Yaw 轴一起运动。此时 JY61P 的 `Yaw` 就是云台自身的 Yaw 角反馈，控制目标应从“补偿外置陀螺仪变化”改为“让云台 Yaw 保持在一个目标角”。

当前 key4 使用的控制结构：

```text
视觉外环：靶心相对画面中心的像素偏差 -> 缓慢修改 yaw_target
IMU 内环：yaw_target - imu_yaw_now -> PID -> MotorA 速度命令
```

其中 IMU 内环负责快速稳定云台角度：

```c
yaw_error = yaw_target - imu_yaw_now;
yaw_speed = PID(yaw_error);
```

视觉外环不直接控制电机，而是改变目标固定角度：

```c
yaw_target += vision_yaw_correction;
```

后续视觉模块输出的是“靶心相对画面中心的像素偏差”。在没有确认摄像头分辨率、水平视场角和标定比例之前，可以先把像素偏差乘以一个可调增益，得到 `vision_yaw_correction`；等相机参数明确后，再换算成角度修正量。

这个架构的好处是：

- 视觉识别失败或丢帧时，只停止更新 `yaw_target`，云台继续保持最后一次目标角。
- IMU 内环可以保持较高频率和较快响应，视觉外环可以低频、慢速修正。
- Yaw 轴控制目标更清晰：IMU 是角度反馈，视觉是目标角修正。
- Pitch 轴后续单独扩展；由于当前 JY61P 只跟随 Yaw 轴，Pitch 暂时不能直接复用这个 IMU 内环。

## 任务一：画心电图

`key=1` 时启动任务一：定点画心电图。当前 `key=1` 对应 `Hardware/Key.c` 中的 PC8 按键。

`key=2` 用于启动或恢复 Yaw 自稳。上电默认不运行 Yaw PID；按下 `key=2` 时会把当前 JY61P 连续 Yaw 记录为目标角，之后 IMU 内环把云台保持在这个角度。任务一启动后会关闭 Yaw 稳向，画完保持电机停止。需要重新稳向时，按 `key=2`。

`key=4` 用于启动视觉瞄准。进入视觉瞄准后会关闭任务一，记录当前 JY61P 连续 Yaw 为 `yawTargetDeg10` 和视觉中心角 `yawCenterDeg10`，同时开启 Yaw 自稳；并把当前 Y 轴位置清为视觉绝对位置零点。摄像头 `updated=1` 时，X 轴像素偏差慢速修改 `yawTargetDeg10`，并叠加视觉前馈速度；持续误差增速代码保留但当前默认关闭。Y 轴根据纵向像素偏差微调绝对位置目标，目标限制在零点上下 `VISION_Y_LIMIT_PULSE` 内。`updated=0` 或超过 `VISION_TIMEOUT_MS` 没有新帧时，视觉增速清零，Yaw 内环继续保持最后一次 `yawTargetDeg10`。

电机轴定义：

| 轴 | 电机地址 | 代码别名 |
| --- | --- | --- |
| X 轴 | `1` | `MotorA` / `ECG_X_MOTOR` |
| Y 轴 | `2` | `MotorB` / `ECG_Y_MOTOR` |

启动任务一时，当前位置视为心电图整体中心位置，并在任务一内部把当前位置定义为 X=0°、Y=0°。后续轨迹点全部使用绝对角度：X 轴先移动到 `+5°` 作为心电图起点；Y 轴不预先下移，直接以当前角度作为心电图基线：

```c
Task1_MoveAbsDeg10(TASK1_ECG_X_HALF_DEG10, 0,
                   TASK1_ECG_SPEED, TASK1_ECG_ARC);
```

之后使用绝对位置模式从 `+5°` 向 `-5°` 画心电图轨迹。当前轨迹按“小波峰、大波峰、中波峰”的顺序重复三次：小波峰相对基线 `+1°` 后回到 `0°`，大波峰相对基线 `+5°` 后回到 `0°`，中波峰相对基线 `+2°` 后回到 `0°`。任务一的逻辑坐标里正 Y 表示波峰向上，但实物 Y 轴方向已通过 `TASK1_ECG_Y_SIGN = -1` 在发送电机命令前反向。每轮 X 方向约移动 `-3.3°`，三轮后到达 `-5°`，保证整体仍从 `+5°` 到 `-5°`。任务一执行期间会先停止当前 Yaw 速度输出，避免 Yaw 稳向控制和画图动作同时给电机发命令。任务一启动后会进入任务模式，画完后保持电机停止，不自动恢复 Yaw 稳向，避免 X 轴被 PID 拉回而额外画线。

当前任务一关键参数集中在 `User/main.c`：

| 参数 | 当前值 | 含义 |
| --- | --- | --- |
| `TASK1_ECG_PULSE_PER_REV` | `3200` | 位置命令换算用脉冲/圈参数 |
| `TASK1_ECG_X_HALF_DEG10` | `50` | X 轴半幅，单位 `0.1°`，即 `5°` |
| `TASK1_ECG_SMALL_WAVE_DEG10` | `10` | 小波峰向上幅度，单位 `0.1°`，即 `1°` |
| `TASK1_ECG_BIG_WAVE_DEG10` | `50` | 大波峰向上幅度，单位 `0.1°`，即 `5°` |
| `TASK1_ECG_MID_WAVE_DEG10` | `20` | 中波峰向上幅度，单位 `0.1°`，即 `2°` |
| `TASK1_ECG_REPEAT_COUNT` | `3` | 小波峰、大波峰、中波峰组合重复次数 |
| `TASK1_ECG_Y_SIGN` | `-1` | 任务一 Y 轴方向修正；只影响心电图任务，不影响视觉 Y 轴 |
| `TASK1_ECG_SPEED` | `80` | 位置模式速度参数 |
| `TASK1_ECG_ARC` | `80` | 位置模式加速度参数 |
| `TASK1_ECG_SEGMENT_DELAY_MS` | `300 ms` | 每段轨迹后等待时间 |

这些参数需要结合纸面实际大小、激光笔线宽、电机方向和速度继续标定。如果驱动器实际脉冲/圈不是 `3200`，先改 `TASK1_ECG_PULSE_PER_REV`。如果任务一 Y 轴实物方向再次相反，优先调整 `TASK1_ECG_Y_SIGN`，不要改通用的 `Motor_MoveAbsolute()`，避免影响其他功能。注意：任务一启动时会调用 `Emm_V5_Reset_CurPos_To_Zero()` 把 X/Y 当前点作为绝对角度零点。

## 电机控制现状

电机地址定义在 `Hardware/Motor.h`：

```c
#define MotorA 1
#define MotorB 2
#define ALL    0
```

当前主流程使用 MotorA 做 Yaw 轴速度控制。MotorB 还没有接入 Pitch 轴主流程。

`Hardware/Motor.c` 已封装：

| 函数 | 用途 |
| --- | --- |
| `Emm_V5_Vel_Control()` | 速度模式命令 |
| `Emm_V5_Pos_Control()` | 位置模式命令 |
| `Emm_V5_Synchronous_motion()` | 多机同步启动 |
| `Emm_V5_Read_Sys_Params()` | 读取电机系统参数；当前主流程的 Yaw 内环已不依赖 `S_CPOS`，该接口保留用于调试/回退 |
| `Emm_V5_ReceiveByte()` | 解析电机串口回包 |
| `Emm_V5_Get_CurPos()` | 取出已解析的电机实时位置 |
| `Emm_V5_Pos_To_Angle10()` | 把电机位置值换算为 `0.1 度`单位 |

当前位置换算使用：

```c
#define EMM_V5_POS_SCALE       65536LL
#define EMM_V5_ANGLE10_PER_REV 3600LL
```

也就是把驱动器位置单位按 `65536` 单位/圈换算为 `360.0 度`。

## JY61P 读取现状

`jy61p_ReceiveData()` 由 `UART4_IRQHandler()` 每收到 1 字节调用一次。当前只识别角度帧：

```text
55 53 ... checksum
```

校验通过后更新：

```c
Roll  = raw_roll  / 32768.0f * 180.0f;
Pitch = raw_pitch / 32768.0f * 180.0f;
Yaw   = continuous_yaw;
```

`Roll`、`Pitch` 仍是 JY61P 原始角度；`Yaw` 已经在 `jy61p.c` 内部处理 `+180/-180` 跳变，外部读取到的是连续角。`Serial_JY61P_Zero_Yaw()` 会向 JY61P 发送解锁、航向角置零、退出配置相关命令，并调用 `JY61P_ResetYawContinuous()` 同步清零软件连续角。当前主程序上电后延时 1 秒执行一次 Yaw 置零。

当前代码中的 UART4 波特率为 `230400`。建议 JY61P 上位机先配置为：通信速率 `230400`、回传速率 `100Hz`、带宽 `42Hz`、内容只勾选“欧拉角”。摄像头 USART2 的 NVIC 抢占优先级为 `0`，JY61P UART4 为 `2`，因此摄像头接收中断优先级更高；正常情况下 JY61P 提高到 100Hz 不会把摄像头 USART2 压住。

## 摄像头 USART2 协议

USART2 当前用于接收摄像头识别结果，硬件引脚为 PA2/PA3。实际发送帧为 5 字节：

```text
FF X Y flag FE
```

| 字节 | 含义 |
| --- | --- |
| `FF` | 帧头 |
| `X` | 靶心相对画面中心的横向偏差，`int8_t` 有符号字节 |
| `Y` | 靶心相对画面中心的纵向偏差，`int8_t` 有符号字节 |
| `flag` | 是否识别到目标，`0` 表示丢失，`1` 表示识别到 |
| `FE` | 帧尾 |

坐标方向约定：

```text
X < 0：靶子在画面中心左边
X > 0：靶子在画面中心右边
Y < 0：靶子在画面中心上面
Y > 0：靶子在画面中心下面
```

示例：

```text
FF 95 D6 01 FE
FF FC 23 01 FE
```

按 `int8_t` 解释，第一帧为 `x=-107`、`y=-42`、`updated=1`，第二帧为 `x=-4`、`y=35`、`updated=1`。

代码中 `USART2_IRQHandler()` 使用 `Serial_RxPacketHandler(..., 3, U2_Serial_RxPacket, ...)` 解析 3 字节 payload；`Serial_Camera_GetData()` 会把 `int8_t` 的 X/Y 扩展为 `int16_t` 供后续视觉外环使用。USART2 接收标志位已声明为 `volatile`，并在中断中维护 `Serial_Camera_GetRxByteCount()` 原始字节计数，便于判断 PA3 是否实际收到数据。注意：如果后续摄像头改成真正的 `int16_t` 双字节坐标，协议应改为 7 字节帧，并同步修改 USART2 解析长度。

## key=4 视觉瞄准

当前代码中视觉瞄准入口为 `Key == 4`，OLED 显示 `M=4`。该模式采用“X/Yaw 视觉外环 + 视觉前馈速度 + IMU 内环速度模式 + Y 轴绝对位置模式”的视觉瞄准逻辑；持续误差增速代码保留为可选开关，当前关闭。

```c
xError = cameraX - VISION_X_TARGET_PX;
signedPixel = xError * VISION_X_SIGN;
stepDeg10 = signedPixel * VISION_YAW_KP_NUM / VISION_YAW_KP_DEN;
stepDeg10 = clamp(stepDeg10, -VISION_YAW_MAX_STEP_DEG10, VISION_YAW_MAX_STEP_DEG10);
yawTargetDeg10 = clamp(yawTargetDeg10 + stepDeg10,
                       yawCenterDeg10 - VISION_X_LIMIT_DEG10,
                       yawCenterDeg10 + VISION_X_LIMIT_DEG10);
```

X 轴方向不再由视觉函数直接发速度命令。当前 X 外环不追 `X=0`，而是追 `VISION_X_TARGET_PX = -9`；也就是摄像头回传 `X=-9` 时认为 X 方向已经对准。X 外环先计算：

```c
xError = cameraX - VISION_X_TARGET_PX;
```

再通过 `VISION_X_SIGN` 换算成 `yawTargetDeg10` 的修正方向。实际的 MotorA 速度命令由 IMU 内环 PID 速度、视觉前馈速度和持续误差增速叠加得到。当前 `VISION_X_BOOST_ENABLED = 0`，因此持续误差增速暂时关闭，`Vision_XPersistentBoostSpeed(cameraX)` 固定返回 `0`：

```c
yawSpeed = Yaw_TrackSpeedPID(yawTargetDeg10, Yaw);
yawSpeed += Vision_XFeedforwardSpeed(cameraX);
yawSpeed += Vision_XPersistentBoostSpeed(cameraX);
yawSpeed = Yaw_LimitSpeed(yawSpeed, YAW_TRACK_SAFE_MAX_SPEED);
```

视觉前馈使用同一个 `cameraX - VISION_X_TARGET_PX` 误差和 `VISION_X_SIGN` 方向，目标是让靶心刚偏出去时电机立刻有速度响应，不必等 `yawTargetDeg10` 累加出足够大的 Yaw 角误差。`VISION_X_SIGN` 用于修正“像素偏差到目标角/前馈速度方向”的符号；如果实物方向反了，优先改这里。

持续误差增速用于处理“跑直线时 X 误差明显存在、但前馈和目标角变化不够快”的情况。该功能当前默认关闭，避免目标附近来回扫动。需要重新试验时，把 `VISION_X_BOOST_ENABLED` 改为 `1`；开启后，`cameraX - VISION_X_TARGET_PX` 经 `VISION_X_SIGN` 换向，如果持续大于 `VISION_X_BOOST_ENABLE_PX`，超过 `VISION_X_BOOST_START_MS` 后开始额外加速度；之后每 `VISION_X_BOOST_STEP_MS` 增加 `1 RPM`，最大不超过 `VISION_X_BOOST_MAX_SPEED`。一旦回到 X 目标附近、丢靶、摄像头超时、切换任务或触发 Yaw 超限保护，`Vision_XPersistentBoostReset()` 会把该额外速度清零。

视觉外环目标角被限制在进入 key4 时的 `yawCenterDeg10 ± VISION_X_LIMIT_DEG10` 内，防止摄像头数据异常时 X/Yaw 轴一直跑。摄像头丢帧或 `updated=0` 时，视觉外环不再更新 `yawTargetDeg10`，但 IMU 内环会继续保持最后一次目标角。

Y 轴不再用速度模式，也不再发相对运动命令。进入视觉瞄准时先把当前 Y 轴位置清零，后续维护 `visionYTargetPulse` 作为视觉目标绝对位置。由于实测激光笔打到靶心时 OLED 显示摄像头 `Y=-70`，当前 Y 轴外环不再追 `Y=0`，而是追 `VISION_Y_TARGET_PX = -70`：

```c
yError = cameraY - VISION_Y_TARGET_PX;
```

`yError < 0` 表示画面 Y 值比目标值更靠上，目标位置向 CCW/向上方向减小；`yError > 0` 表示画面 Y 值比目标值更靠下，目标位置向 CW/向下方向增加。为避免视觉外环比电机响应更快而来回摆动，Y 轴使用单独的像素死区，并且每 `VISION_Y_UPDATE_PERIOD_MS` 最多更新一次目标。目标被限制在当前位置零点的上下 `10°` 内，然后通过绝对位置模式发送：

```c
Emm_V5_Pos_Control(ECG_Y_MOTOR, direction, VISION_Y_POS_SPEED,
                   VISION_Y_POS_ACC, pulse, 1, 0);
```

其中 `raF=1` 表示绝对位置模式，`snF=0` 表示直接执行，不再等待同步启动。该函数已经去掉原先的 `Delay_ms(10)`，Y 轴位置命令发出后立即返回，避免阻塞主循环里的 X/Yaw IMU 内环。X/Yaw 外环加入死区、目标角步长和目标角限幅，Y 轴加入死区、绝对位置限幅：

| 参数 | 当前值 | 含义 |
| --- | --- | --- |
| `VISION_X_DEADBAND_PX` | `3` | X 轴视觉外环死区，`cameraX - VISION_X_TARGET_PX` 进入该范围后不再修改 Yaw 目标角 |
| `VISION_YAW_UPDATE_PERIOD_MS` | `10 ms` | X/Yaw 视觉外环目标角更新间隔 |
| `VISION_YAW_KP_NUM` / `VISION_YAW_KP_DEN` | `6 / 15` | X 像素误差到目标角步进量的比例，单位为 `0.1°` |
| `VISION_YAW_MAX_STEP_DEG10` | `30` | 单次视觉外环最多修改 `3.0°` 目标角，最大目标变化约 `300°/s` |
| `VISION_X_LIMIT_DEG10` | `6400` | X/Yaw 视觉目标角限幅，单位 `0.1°`，即进入视觉追踪时中心角左右 `640°` |
| `VISION_TIMEOUT_MS` | `200 ms` | 超过该时间未收到新视觉帧则停止更新视觉目标；Yaw 内环继续保持最后目标角 |
| `VISION_X_TARGET_PX` | `-9` | X 轴视觉目标像素值；摄像头回传 X 为该值时认为 X 方向对准 |
| `VISION_X_SIGN` | `-1` | X 像素偏差到 Yaw 目标角修正方向的符号，实物方向反了就改为 `1` |
| `VISION_X_FF_DEADBAND_PX` | `5` | X 轴视觉前馈死区，误差进入该范围后前馈速度为 `0` |
| `VISION_X_FF_KP_NUM` / `VISION_X_FF_KP_DEN` | `1 / 15` | X 像素误差到前馈速度的比例，当前约每 `15 px` 给 `1 RPM` |
| `VISION_X_FF_MAX_SPEED` | `10` | X 轴视觉前馈速度最大值，单位 RPM |
| `VISION_X_BOOST_ENABLED` | `0` | 持续误差增速总开关；`0` 表示关闭，`1` 表示开启 |
| `VISION_X_BOOST_START_MS` | `80 ms` | X 误差持续超过 `VISION_X_BOOST_ENABLE_PX` 该时间后，开始加入持续误差增速 |
| `VISION_X_BOOST_STEP_MS` | `40 ms` | 持续误差增速开始后，每继续持续该时间增加 `1 RPM` |
| `VISION_X_BOOST_MAX_SPEED` | `15` | 持续误差增速最大额外速度，单位 RPM |
| `VISION_X_BOOST_TICK_MS` | `10 ms` | 持续误差计时步长，与当前 TIM4 控制节拍一致 |
| `VISION_X_BOOST_ENABLE_PX` | `12` | 持续误差增速启用阈值；X 误差不超过该值时清零 boost，避免目标附近来回扫动 |
| `VISION_Y_POS_SPEED` | `1` | Y 轴位置模式速度参数 |
| `VISION_Y_POS_ACC` | `1` | Y 轴位置模式加速度参数 |
| `VISION_Y_POS_STEP_PULSE` | `1` | Y 轴每次视觉修正的最大目标步进脉冲数 |
| `VISION_Y_POS_MIN_STEP_PULSE` | `1` | Y 轴每次视觉修正的最小目标步进脉冲数 |
| `VISION_Y_PIXEL_PER_STEP` | `1` | Y 轴像素误差到脉冲步进的比例；误差越大，单次步进越接近最大值 |
| `VISION_Y_DEADBAND_PX` | `3` | Y 轴独立像素死区，用于抑制上下抖动 |
| `VISION_Y_UPDATE_PERIOD_MS` | `50 ms` | Y 轴目标更新间隔；降低纵向位置命令频率，减小上下卡顿和过冲 |
| `VISION_Y_LIMIT_PULSE` | `300` | Y 轴绝对目标限幅，单位为驱动器位置脉冲 |
| `VISION_Y_TARGET_PX` | `-70` | Y 轴视觉目标像素值；激光打到靶心时摄像头回传的 Y 值 |

Y 轴绝对位置目标的符号约定为：正目标对应 CW 向下，负目标对应 CCW 向上。

OLED 调试页用于现场判断 key4 和摄像头数据是否进入主控：

```text
M:4 U:1 B:123
X:-0107 Y:-0042
G:+000.0 E:+000
T:+000.0 V:+001
```

含义：

| 字段 | 含义 |
| --- | --- |
| `M` | 当前按键模式：`0` 空闲，`1` 任务一心电图，`2` Yaw 稳向，`4` 视觉瞄准 |
| `U` | 摄像头识别标志位，即协议里的 `flag`，`1` 表示识别到目标 |
| `B` | USART2 原始接收字节计数的后三位；会变化说明 PA3 正在收到字节，不变化优先查接线、波特率或是否烧录最新固件 |
| `X` / `Y` | 最近一次收到的摄像头像素偏差 |
| `G` | 当前 JY61P 连续 Yaw，单位为度，用来确认陀螺仪数据是否在主循环里变化 |
| `E` | Yaw 目标角减当前 Yaw 的误差，单位 `0.1°`，显示限幅为 `±999` |
| `T` | 当前 Yaw 目标角，单位为度；key2/key4 启动时先锁定为当前 JY61P Yaw |
| `V` | 当前 X/Yaw 最终速度命令；视觉瞄准中为 IMU 内环 PID 速度、视觉前馈速度和持续误差增速叠加后的结果。当前 boost 关闭，所以实际为 PID + 前馈 |

OLED 调试页不再每 `100 ms` 清空整行重画，而是第一次写入固定标签，后续只覆盖数字字段，减少屏幕闪烁。

如果按下 key4 后 `M` 仍不是 `4`，优先检查按键读取；当前代码中 PC6 返回 `Key == 4` 并进入 runMode `4`，PC9 返回 `Key == 3` 但当前主流程未使用。如果 `B` 不变化，说明 USART2 中断没有收到摄像头原始字节，优先检查摄像头 TX 是否接到 PA3、GND 是否共地、摄像头是否 115200 发送，以及是否烧录了最新固件。如果 `B` 在变化但 `X/Y/U` 不更新，优先检查帧头帧尾、波特率和协议长度。如果 `G` 不变化，优先检查 UART4/JY61P 接线、波特率和角度包解析；如果 `G` 会变化但 `V` 一直为 `0`，优先检查 `T` 是否已经接近 `G`、`E` 是否进入死区，以及 `VISION_X_SIGN` 方向是否需要反向。如果 Y 电机不动，而 key1 的 Y 轴可以正常画心电图，说明电机使能、地址和 USART1 基本可用，此时重点检查 key4 的位置命令参数是否过小。当前 Y 轴每 `50 ms` 按像素误差改 `1` 个脉冲，速度为 `1`；如仍抖动，优先增大 `VISION_Y_DEADBAND_PX` 或 `VISION_Y_PIXEL_PER_STEP`。

## 当前进度

- 已有 STM32F103RC Keil 工程，标准外设库工程可构建。
- 已接入 JY61P UART4 接收中断，并能解析连续 Yaw 角。
- 已封装张大头 EMM V5.0 闭环步进电机的速度模式、位置模式、多机同步命令和实时位置读取。
- 当前主流程已经切换为 MotorA Yaw 速度闭环：目标来自按键锁定/视觉外环修正的 `yawTargetDeg10`，反馈来自 JY61P 当前连续 Yaw。
- 已加入 TIM4 10 ms 控制节拍，主循环中只处理标志位，避免在中断中做复杂控制。
- key4 的 Y 轴位置命令已改成发出后立即返回，不再在 `Vision_YPositionGoto()` 内部 `Delay_ms(10)` 阻塞 X/Yaw 内环。
- `Roll`、`Pitch`、`Yaw` 和 `last_Yaw` 已改为 `volatile`，避免 UART4 中断更新的 IMU 数据在主循环中被编译器缓存。
- 已加入 Yaw 自稳安全保护：实际 Yaw 超过启动中心 ±80° 后停机并退出自稳；PID 最大速度和最终电机速度均由对应限速参数约束。
- 已加入 Yaw PID 防抖滞回：误差进入 ±0.8° 停车，停住后误差超过 ±1.5° 才重新启动，并取消最小强制速度。
- key4 视觉追踪已从 key2 定点稳向分离：X/Yaw 外环最大目标变化由 `VISION_YAW_MAX_STEP_DEG10` 和 `VISION_YAW_UPDATE_PERIOD_MS` 限制，Y 轴目标更新节拍为 `VISION_Y_UPDATE_PERIOD_MS`。
- 视觉追踪的 X/Y 轴目标已改为摄像头回传目标值：X 外环使用 `cameraX - (-9)` 作为误差，Y 外环使用 `cameraY - (-70)` 作为误差。
- X/Yaw 已加入视觉前馈速度：`Vision_XFeedforwardSpeed(cameraX)` 会直接叠加到 IMU 内环 PID 速度上，最终仍由 `YAW_TRACK_SAFE_MAX_SPEED` 做总限速。
- X/Yaw 已保留持续误差增速开关：当前 `VISION_X_BOOST_ENABLED = 0`，该项不参与最终速度；需要重试追不上靶子的场景时再改为 `1`。
- 任务一心电图的 Y 轴方向已用 `TASK1_ECG_Y_SIGN = -1` 单独反向，避免影响视觉追靶的 Y 轴控制。
- OLED 调试页已加入当前陀螺仪 Yaw、目标 Yaw、误差和 X/Yaw 输出速度，并改为定点覆盖刷新，减少闪烁。
- 摄像头数据已从 USART3 迁移到 USART2 PA2/PA3；主流程不再使用 USART2 输出调试文本，USART2 接收标志位已改为 `volatile`，OLED `B` 字段可观察原始接收字节计数。
- key4 视觉瞄准入口为 `Key == 4`；当前按键映射为 PC8=`1`、PC5=`2`、PC9=`3`、PC6=`4`，其中 PC9/`Key == 3` 当前未在主流程中启用。
- 已加入 Yaw 连续角处理，避免 `+180` 与 `-180` 边界跳变导致目标突变。
- 当前已接入 key4 视觉外环；Pitch/Y 轴仍先用视觉绝对位置目标控制，尚未加入独立 IMU 内环。

## 待确认与待优化

1. 确认 IMU 和电机方向：当前代码使用 `YAW_TARGET_SIGN = 1.0f`，视觉外环使用 `VISION_X_SIGN = -1`；实物方向反了优先调整这两个符号。
2. 确认 JY61P 安装方式：当前 key2/key4 按 IMU 跟随 Yaw 轴的自稳逻辑运行，如果 JY61P 仍外置，控制含义会和旧版不同。
3. 确认 key4 启动按键：当前代码分支为 `Key == 4` 进入 runMode `4`，对应 `Hardware/Key.c` 中的 PC6；OLED 上 `M=4` 表示已经进入视觉瞄准模式。
4. 调整 PID 参数：当前 `P=3.00`、`I=0`、`D=0.4`；key2 最终限速 `20 RPM` 并加入 ±0.8°/±1.5° 滞回死区，key4 最终限速 `50 RPM` 并使用 ±0.3° 追踪死区，需要结合 OLED 显示和实物响应继续调试。
5. 增加机械限幅：对目标角度、最大速度、最大加速度做限制，避免云台突然大幅动作。
6. 处理 IMU/摄像头通信超时：摄像头超时当前只冻结目标角，后续可增加 IMU 超时后停止 MotorA 输出。
7. 继续实测 IMU 内环 PID：观察 `yawTargetDeg10`、当前 Yaw、速度和误差，确认不会过冲或长时间振荡。
8. 继续标定视觉外环：根据摄像头视场角和目标距离，调 `VISION_YAW_KP_DEN`、`VISION_YAW_MAX_STEP_DEG10` 和 `VISION_YAW_UPDATE_PERIOD_MS`。
9. 扩展 Pitch 轴：当前 MotorB 尚未接入 Pitch 补偿；由于当前 JY61P 只跟随 Yaw 轴，Pitch 需要单独设计反馈来源或先用视觉修正。

## 下一步计划

1. 用 OLED 观察 Yaw 目标角、JY61P 当前 Yaw、速度和误差，先把 Yaw 轴自稳调通。
2. 根据实物方向确认 `YAW_TARGET_SIGN`。
3. 先保持 `YAW_SPEED_ACC = 0`，通过 `YAW_HOLD_SAFE_MAX_SPEED`、`YAW_TRACK_SAFE_MAX_SPEED`、视觉前馈和持续误差增速逐步调追踪速度，确认不会正反馈后再继续提高。
4. 确认 JY61P 已装到云台 Yaw 轴后，验证固定目标角跟踪：

```c
yaw_error = yaw_target - imu_yaw_now;
```

5. 加入通信超时和机械限幅保护。
6. 继续调试摄像头模块，确认靶心相对画面中心的像素偏差方向。
7. 调整视觉像素偏差到 `yaw_target` 修正量的比例和节拍。
8. 将 Pitch 轴 MotorB 接入，完成二维稳向。
9. 形成最终控制：

```c
gimbal_target = target_angle_from_lock + vision_correction;
```

## 构建方式

1. 用 Keil uVision 打开 `Project.uvprojx`。
2. 选择 `Target 1`。
3. 执行 Rebuild。
4. 构建产物位于 `Objects/Project.axf`。
5. 构建日志见 `Objects/Project.build_log.htm`。

## 开源发布说明

- 仓库发布时保留工程源码、Keil 工程文件 `Project.uvprojx`、README 和第三方版权说明。
- `Objects/`、`Listings/`、`DebugConfig/`、Keil 用户会话文件、构建产物和临时文件已通过 `.gitignore` 排除。
- `.gitattributes` 已设置常见源码、Markdown 和 Keil 工程文件为文本文件，减少不同系统间换行符差异。
- `Library/` 和 `Start/` 中包含 STMicroelectronics STM32F10x 标准外设库和 ARM CMSIS 文件，相关文件保留原始版权声明；详见 `THIRD_PARTY_NOTICES.md`。
- 项目自写代码按 MIT License 开源；第三方库文件仍保留并遵循其原始版权声明。

## 维护约定

- 后续每次修改硬件连接、串口配置、电机控制模式、主流程、PID 参数、调试输出格式或实测结论，都必须同步更新本 README。
- 如果代码从速度模式切回位置模式，或加入 Pitch、视觉、限位、通信保护等功能，也要同步更新“当前主流程”“当前进度”“待确认与待优化”。
- 临时测试代码可以保留，但要在 README 中说明当前主流程实际调用了哪些模块，避免 README 与代码状态再次分叉。
- 电机方向、零点、脉冲/圈、机械限位、最大安全速度、最大安全角度等实物参数确认后，应记录到“硬件与工程环境”或新增“标定参数”章节。
- 每次完成代码改动后，至少检查一次 README 中相关描述是否仍然准确；如果构建过工程，也同步更新最近构建结果。
