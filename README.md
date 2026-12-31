# 32H723 电机控制工程

基于 **DM-MC-Board02**（STM32H723VGT6）的电机控制固件，使用 **FreeRTOS + STM32 HAL + CMake/Ninja**。

> 本人能力有限，部分代码由 AI 协助完成，框架借鉴 trobot，整体经 AI 审查优化。  
> 彩蛋：`buzzer_play_music()` 有好听的~

考核项目使用：接入遥控和电机后，亮蓝灯，为未使能状态，然后向下拨动右拨杆，灯光变绿，这时左摇杆可以上下控制速度（PID速度环）
## 功能

| 模块 | 说明 |
|------|------|
| GM6020 | FDCAN 电流模式，分组发送，反馈解析，带反馈时间戳 |
| 电机控制 | 速度环 PID、遥控器使能、失联/故障状态机、0 A 安全输出 |
| DR16 | UART5 + DMA，100 ms 离线保护，已接入 `motor_control` |
| BMI088 + 姿态 | SPI2 读取，Mahony 互补滤波，1 kHz；无磁力计时 yaw 会漂移 |
| WS2812 | 状态灯：未使能蓝、运行绿、失联黄绿、故障红绿 |
| 蜂鸣器 | TIM12 PWM，支持报警音和 `buzzer_play_music()` 播放音乐 |
| VOFA | USART10 FireWater，9 通道 @ 100 Hz |
| 串口指令 | 接收和入队已通，`Command_GetCommand()` 尚无调用方 |
| 达妙 DM-J4310P | 占位，未实现 |

## 硬件

| 外设 | 引脚 | 用途 |
|------|------|------|
| FDCAN1 | PA11 RX / PA12 TX | GM6020，1 Mbps |
| UART5 | PC12 TX / PD2 RX | DR16，100000 bps 8E1 |
| USART10 | PE2 RX / PE3 TX | 上位机指令 + VOFA，115200 bps 8N1 |
| SPI2 | PC0 加速度 CS / PC3 陀螺 CS | BMI088 |
| SPI6 | — | WS2812 |
| TIM12 CH2 | PB15 | 蜂鸣器 PWM |
| DMA1 Stream0/1 | — | USART10 RX/TX |
| DMA1 Stream2 | — | UART5 RX（CIRCULAR） |

DR16 为反相 DBUS 电平，DM-MC-Board02 已带反相电路；移植到其他板子需确认硬件反相。

## 任务

`Core/Src/freertos.c`，`configTICK_RATE_HZ = 1000`：

| 任务 | 优先级 | 栈 | 周期 | 工作 |
|------|--------|----|------|------|
| `defaultTask` | Normal | 128 words | 1 ms | `motor_control_init()`，然后循环 `motor_control_update()` |
| `myTask02` | Low | 128 words | 100 ms | 读取电机状态，驱动 WS2812 |
| `attitudeTask` | High | 256 words | 1 ms | BMI088 读取 + Mahony 更新 |
| `attitudeOutTask` | Low | 512 words | 10 ms | USART10 输出 9 通道数据 |

- `motor_control_update()` 内部已调用 `dr16_update()`，不要在其他任务重复调用。
- 1 kHz 任务使用 `osDelayUntil()`；WS2812 发送放在低优先级任务中。

## 电机控制

状态：

| 状态 | 值 | 含义 |
|------|----|------|
| `MOTOR_STATE_DISABLED` | 0 | 未使能，安全停机 |
| `MOTOR_STATE_RUN` | 1 | 速度闭环 |
| `MOTOR_STATE_RC_LOST` | 2 | 遥控器失联 |
| `MOTOR_STATE_FAULT` | 3 | 电机反馈超时 |

- 优先级：`FAULT > RC_LOST > 正常运行`。
- 使能：遥控器和电机反馈正常、四个摇杆回中、右拨杆 `S1` 从关闭档上拨。
- 失联、反馈超时、退出 `RUN` 后都会回到 `DISABLED`，恢复后不会自动启动，必须重新使能。
- 非 `RUN` 状态都会 `PID_Reset()` 并持续发送 0 A。电流模式下 0 A 是自由滑行，不是主动刹车。
- 参数：目标 ±200 rpm，摇杆死区 ±30，反馈超时 50 ms，电流限幅 ±1 A。
- 速度环 PID：`Kp=0.01`、`Ki=0.0001`、`Kd=0`，输出限幅 ±1 A，需保持 1 ms 周期。
- 左摇杆垂直通道是 `ch3`；反馈超时同时检查 `m1.online` 和 `m1.last_rx_tick`。

### 调参

速度环真正生效的是 `motor_control.c` 里的 `speed_pid`：

```c
PID_Init(&speed_pid, 0.01f, 0.0001f, 0.0f, MOTOR_CURRENT_MAX, 500.0f);
```

- `freertos.c` 的 `spd_pid` / `pos_pid` 未使用，不要调。
- 先调 `Kp`；有静差再小加 `Ki`；先保持 `Kd=0`。
- 每次只改一个参数，用 VOFA 看 `target_rpm`、`actual_rpm`、`current_A`、`state`。
- 输出已到 ±1 A 仍跟不上时，再考虑调整 `MOTOR_CURRENT_MAX`。
- 姿态参数在 `attitude.h` 的 `ATT_KP` / `ATT_KI`，不是电机 PID。

## LED 和串口

LED：

| 状态 | LED |
|------|-----|
| 未使能 | 蓝常亮 |
| 运行 | 绿常亮 |
| 遥控器失联 | 黄绿闪 |
| 电机故障 | 红绿闪 |

`main.c` 目前只调用 `ws2812_init()`；需要初始化红灯时可在其后调用 `RGB_ture()`。

VOFA 输出，USART10 115200 8N1，100 Hz：

```text
roll,pitch,yaw,target_rpm,actual_rpm,current_A,rc_online,motor_online,state
```

## 构建

工具：`arm-none-eabi-gcc`、CMake ≥ 3.22、Ninja、OpenOCD。

```bash
cmake --preset Debug
cmake --build --preset Debug
```

或：

```bash
cmake -B build/Debug -G Ninja -DCMAKE_TOOLCHAIN_FILE=cmake/gcc-arm-none-eabi.cmake -DCMAKE_BUILD_TYPE=Debug
cmake --build build/Debug
```

输出 `build/Debug/32H723.elf`。当前约为：

```text
FLASH 91616 B / 1 MB  (8.7%)
DTCM  23224 B / 128 KB (17.7%)
RAM_D3  212 B / 16 KB  (1.3%)
```

## 烧录

使用配置：

```text
E:\env\openocd\scripts\stm32h723-stlink.cfg
```

在工程根目录执行：

```powershell
& "E:\env\openocd\bin\openocd.exe" `
  -s "E:\env\openocd\share\openocd\scripts" `
  -f "E:\env\openocd\scripts\stm32h723-stlink.cfg" `
  -c "program build/Debug/32H723.elf verify reset exit"
```

板载 Type-C 口即 ST-LINK。若克隆版 ST-LINK 连接不稳定，取消 cfg 第 19 行 `adapter speed 1000` 的注释。

## 注意

- 手写代码只放 `/* USER CODE BEGIN */` 和 `/* USER CODE END */` 之间。
- DMA 缓冲必须在 SRAM4（`__attribute__((section(".sram4_dma")))`），DTCM 不能被 DMA 访问；CubeMX 重新生成后检查链接脚本里的 `.sram4_dma` 段是否还在。
- 示例：

```c
motor_control_init();
/* 1 ms 任务中 */
motor_control_update();
```

```c
buzzer_play_music();   // 阻塞播放，放低优先级任务
```

## 已知事项

- 串口指令尚无调用方。
- 位置环代码仍为注释状态；`spd_pid` / `pos_pid` 未使用会有编译警告。
- CAN 接收回调一次只取一帧，高负载可能丢帧。
- `command.c` 的 length 字段缺少下限校验。
- `Vofa_FireWater()` 使用静态缓冲区和 DMA，未检查发送完成。
- 无磁力计时 yaw 会缓慢漂移。
- 达妙 DM-J4310P 驱动未实现。

## 许可

HAL 库与 FreeRTOS 分别遵循 ST BSD-3-Clause 与 MIT 许可；应用代码许可由仓库维护者指定。
