# 32H723 电机控制工程

基于 **DM-MC-Board02** 开发板（STM32H723VGT6，Cortex-M7 @ 550MHz）的电机控制固件，
使用 **FreeRTOS + STM32 HAL + CMake/Ninja** 构建。

本人能力有限，部分代码由ai编译完成，部分代码为网络资源借鉴，框架部分借鉴trobot代码框架，代码整体经ai审查优化

当前实现了：

- GM6020 电流模式速度闭环；
- DR16 遥控器控制、遥控器失联保护；
- 电机反馈超时保护、安全使能流程；
- BMI088 姿态解算（Mahony 互补滤波，1 kHz）；
- WS2812 状态灯；
- USART10 串口遥测（VOFA FireWater，9 通道）；
- 串口指令接收与环形缓冲区（指令解析尚未接入控制）。
—buzzer_play_music有好听的~
## 功能一览

| 模块 | 文件 | 功能 | 状态 |
|------|------|------|------|
| GM6020 电机驱动 | `components/Src/gm6020.c` | FDCAN 控制大疆 GM6020，电压/电流双模式，分组组帧（一帧带 4 电机），反馈解析（角度/转速/电流/温度） | ✅ 可用，反馈时间戳用于超时判断 |
| 电机控制 | `app/Src/motor_control.c` | 速度环 PID、遥控器使能、失联/故障状态机、0 A 安全输出、状态查询 | ✅ 已接入 `defaultTask` |
| DR16 遥控器驱动 | `components/Src/dr16.c` | UART5 + DMA 循环接收，18 字节帧解析（摇杆/拨杆/拨轮/鼠标/键盘），自动同步，100 ms 离线保护 | ✅ 已接入 `motor_control` |
| 串口指令链路 | `bsp/Src/uart.c` + `components/Src/command.c` | USART10 + DMA 接收，数据入环形队列，`Command_GetCommand()` 按 0xAA 包头+长度+校验和提取指令 | ⚠️ 接收/入队已通，指令解析尚无调用方 |
| BMI088 惯导 | `bsp/Src/bsp_imu.c` | SPI2 读取三轴加速度（g）与角速度（°/s），自检 ID、量程/带宽配置 | ✅ 可用 |
| 姿态解算 | `app/Src/attitude.c` | Mahony 互补滤波，四元数转欧拉角，1 kHz 更新，带频率/耗时统计 | ✅ 已运行于 `attitudeTask`，无磁力计时 yaw 会缓慢漂移 |
| PID 控制器 | `app/Src/pid.c` | 位置式 PID，输出限幅 + 积分限幅 | ✅ 可用 |
| VOFA 遥测 | `app/Src/vofa.c` | FireWater 数字 CSV、JustFloat 二进制格式 | ✅ 9 通道 @ 100 Hz |
| WS2812 灯珠 | `bsp/Src/ws2812_h723.c` | SPI 3bit 编码驱动单灯珠，提供 `RGB_DISABLED` / `RGB_RUN` / `RGB_RC_LOST` / `RGB_FAULT` 状态灯函数 | ✅ 已用于状态指示 |
| 蜂鸣器 | `bsp/Src/buzzer.c` | TIM12 PWM 报警音 | ✅ 可用 |
| CAN 底层 | `bsp/Src/bsp_can.c` | FDCAN1 经典 CAN 1 Mbps，发送 + 接收回调注册 | ✅ 可用 |
| 达妙 DM-J4310P | `components/Src/DMj430p.c` | 达妙电机驱动 | 🚧 占位，未实现 |

## 硬件资源占用

| 外设 | 引脚 | 用途 | 参数 |
|------|------|------|------|
| FDCAN1 | PA11(RX) / PA12(TX) | GM6020 电机总线 | 经典 CAN，1 Mbps，采样点 80% |
| UART5 | PC12(TX) / PD2(RX) | DR16 接收机（DBUS） | 100000 bps 8E1，驱动初始化时自动改写校验位 |
| USART10 | PE2(RX) / PE3(TX) | 上位机指令 + VOFA 遥测 | 115200 bps 8N1 |
| SPI2 | CS: PC0(加速度) / PC3(陀螺) | BMI088 | ±6g / ±2000°/s |
| SPI6 | — | WS2812 灯珠 | 3.125 Mbps，3bit 编码 |
| TIM12 CH2 | — | 蜂鸣器 PWM | — |
| DMA1 Stream0/1 | — | USART10 RX/TX | NORMAL 模式 |
| DMA1 Stream2 | — | UART5 RX | CIRCULAR 模式 |

> DR16 接收机信号是反相的 DBUS 电平，DM-MC-Board02 板上已带反相电路，直接插接收机即可；
> 若移植到其他板子，需确认 RX 前端有硬件反相，否则收不到数据。

## 软件架构

```
Core/            CubeMX 生成层（时钟/外设初始化/中断入口/FreeRTOS 任务入口）
bsp/             板级驱动：CAN、串口、IMU、灯珠、蜂鸣器
components/      设备驱动：GM6020、DR16、指令协议、达妙(占位)
app/             应用层：PID、姿态解算、电机控制、VOFA
cmake/           工具链文件 + CubeMX 生成源清单
Drivers/         ST HAL 库（已随仓库分发）
Middlewares/     FreeRTOS 内核（已随仓库分发）
```

FreeRTOS 任务（`Core/Src/freertos.c`，`configTICK_RATE_HZ = 1000`）：

| 任务 | 优先级 | 栈 | 周期 | 主要工作 |
|------|--------|----|------|----------|
| `defaultTask` | Normal (24) | 128 words | 1 ms | 调用 `motor_control_init()` 一次，循环执行 `motor_control_update()` |
| `myTask02` | Low (8) | 128 words | 100 ms | 读取 `motor_control_get_status()`，驱动 WS2812 状态灯 |
| `attitudeTask` | High (40) | 256 words | 1 ms | 读取 BMI088，执行 Mahony 姿态更新 |
| `attitudeOutTask` | Low (8) | 512 words | 10 ms | 通过 USART10 输出姿态 + 电机状态，共 9 通道 |

说明：

- `motor_control_update()` 内部会调用 `dr16_update()`，不要再在其它任务中重复调用。
- 1 kHz 控制任务使用 `osDelayUntil()` 固定周期，而不是 `osDelay()`。
- WS2812 的 330 µs 关中断发送放在低优先级 LED 任务中，不放入电机控制任务。
- 串口输出使用 `Vofa_FireWater()`，其内部是静态缓冲区 + DMA 发送。

## 电机控制逻辑

### 状态定义

`motor_control.h` 中的状态：

| 状态 | 值 | 含义 |
|------|----|------|
| `MOTOR_STATE_DISABLED` | 0 | 未使能，安全停机 |
| `MOTOR_STATE_RUN` | 1 | 已使能，速度闭环 |
| `MOTOR_STATE_RC_LOST` | 2 | 遥控器失联 |
| `MOTOR_STATE_FAULT` | 3 | 电机反馈超时/故障 |

状态优先级：

```
FAULT > RC_LOST > 正常运行
```

### 使能流程

1. 遥控器在线、电机反馈正常；
2. 四个摇杆回中（±30 死区）；
3. 右拨杆 `S1` 在关闭档；
4. 右拨杆上拨，进入 `RUN`。

运行中把拨杆拨回关闭档，会退出 `RUN` 并进入 `DISABLED`。

遥控器失联或电机反馈超时后，即使恢复通讯，也只回到 `DISABLED`，不会自动启动，必须重新执行“关闭档 → 回中 → 上拨”。

### 安全输出

以下情况都会：

- `PID_Reset()` 清除积分和历史误差；
- 电流指令设为 0 A；
- 继续调用 `gm6020_flush()` 发送整组 CAN 帧。

```text
DISABLED / RC_LOST / FAULT -> 0 A，持续发送
```

GM6020 电流模式下 0 A 表示零转矩/自由滑行，不是主动刹车。有重力负载的机构需要额外的机械制动或限位。

### 当前参数

```c
#define MOTOR_RPM_MAX        200.0f   // 最大目标转速 rpm
#define MOTOR_STICK_MAX      660.0f   // 摇杆满量程
#define MOTOR_DEAD           30       // 摇杆回中/油门死区
#define MOTOR_FB_TIMEOUT_MS  50U      // 电机反馈超时
#define MOTOR_CURRENT_MAX    1.0f     // 速度环输出电流限幅 A
```

速度环 PID：

```c
Kp = 0.01f
Ki = 0.0001f
Kd = 0.0f
积分限幅 = 500.0f
输出限幅 = ±1.0 A
```

- 左摇杆垂直通道为 `ch3`；
- `ch3` 向上为正目标转速，向下为负目标转速；
- 右拨杆 `S1` 上拨使能；
- PID 按 1 ms 固定周期运行，`PID_Calc()` 内部没有显式 `dt`，控制任务周期不能随意改变。

### 电机反馈超时

`gm6020_t` 中有 `last_rx_tick`，每次解析到有效反馈帧时记录 `HAL_GetTick()`：

```c
m->online = true;
m->last_rx_tick = HAL_GetTick();
```

`motor_control_update()` 判断：

```c
fb_online = m1.online && ((now - m1.last_rx_tick) <= MOTOR_FB_TIMEOUT_MS);
```

只判断 `m1.online` 无法发现运行中拔掉 CAN 线的问题，因为该标志置位后不会自动清零。

## LED 灯语

`myTask02` 每 100 ms 读取一次电机状态，并调用 `RGB_*` 函数：

| 状态 | LED |
|------|-----|
| 未使能 `DISABLED` | 绿常亮 |
| 运行 `RUN` | 蓝常亮 |
| 遥控器失联 `RC_LOST` | 黄闪 |
| 电机反馈故障 `FAULT` | 红闪 |

说明：

- 黄闪/红闪使用 `HAL_GetTick() / 250U` 非阻塞判断，约 2 Hz，不会阻塞任务；
- `main.c` 当前只调用了 `ws2812_init()`，初始化阶段灯是灭的；
- `RGB_ture()` 是红色初始化灯函数，如果需要在调度器启动前显示初始化红灯，可在 `main.c` 的 `ws2812_init(&hspi6);` 后调用它。

## VOFA 串口输出

`attitudeOutTask` 每 10 ms 输出一行，共 9 个通道：

```text
roll,pitch,yaw,target_rpm,actual_rpm,current_A,rc_online,motor_online,state
```

对应关系：

| 通道 | 内容 |
|------|------|
| 1 | roll，单位 ° |
| 2 | pitch，单位 ° |
| 3 | yaw，单位 ° |
| 4 | 目标转速 rpm |
| 5 | 实际转速 rpm |
| 6 | PID 输出电流 A |
| 7 | 遥控器在线，0/1 |
| 8 | 电机反馈在线，0/1 |
| 9 | 电机状态 0~3 |

串口设置：

```text
USART10，115200 bps，8N1
```

VOFA+ 选择 FireWater 模式即可看到 9 条曲线。

注意：

- `Vofa_FireWater()` 使用静态缓冲区 + DMA 发送，没有等待发送完成的检查；
- 当前 100 Hz、约 50~60 字节/行，在 115200 bps 下需要留出足够的发送时间；
- 如果提高输出频率、增加通道数或降低波特率，可能出现缓冲区被下一帧覆盖，建议检查 UART 发送忙状态后再写入。

## 内存布局（重要，移植时勿删）

本工程 `.data/.bss` 默认链接在 **DTCM**（0x20000000），**DMA1/DMA2 无法访问 DTCM**。
所有 DMA 缓冲必须通过 `__attribute__((section(".sram4_dma")))` 放入 SRAM4（0x38000000，D3 域），
链接脚本 `STM32H723xG_flash.ld` 已定义 `.sram4_dma >RAM_D3` 输出段。
读取 DMA 缓冲前需调用 `SCB_InvalidateDCache_by_Addr()`（DCache 未开启时无副作用）。
新增 DMA 外设时照此办理，否则表现为“DMA 收不到数据/全 0”。

## 在另一台电脑上构建

仓库已包含全部依赖源码：`Drivers/`（ST HAL 库）、`Middlewares/`（FreeRTOS 内核）、
`32H723.ioc`（CubeMX 工程文件）。**clone 后装好工具链即可直接编译，无需 CubeMX 生成任何代码。**
CubeMX 仅在需要修改外设/时钟配置时才用得上（打开根目录的 `.ioc` 即可）。

### 1. 安装工具（Windows / Linux / macOS 通用）

| 工具 | 版本要求 | 说明 |
|------|----------|------|
| arm-none-eabi-gcc | ≥ 10（推荐 12 以上） | [Arm GNU Toolchain 官网](https://developer.arm.com/downloads/-/arm-gnu-toolchain-downloads)下载，安装时勾选“Add path to environment”，装完 `arm-none-eabi-gcc --version` 能输出版本即 OK |
| CMake | ≥ 3.22 | [cmake.org](https://cmake.org/download/) |
| Ninja | 任意较新版 | [GitHub Releases](https://github.com/ninja-build/ninja/releases) 下载单文件，放进 PATH |
| STM32CubeMX | ≥ 6.x（可选） | [ST 官网](https://www.st.com/en/development-tools/stm32cubemx.html)，仅修改外设/时钟配置时需要，编译不需要 |
| OpenOCD | 任意较新版 | 通过 `stm32h723-stlink.cfg` 经 ST-LINK 烧录/调试 |
| Git | 任意 | 拉代码 |

Windows 下推荐直接用 **CLion**（自带 CMake/Ninja，识别 `CMakePresets.json`）或 VS Code + CMake Tools 插件。

### 2. 拉取代码

```bash
git clone <你的仓库地址>
cd 32H723
```

### 3. 配置 + 编译

```bash
cmake --preset Debug
cmake --build --preset Debug
```

等价的手动命令：

```bash
cmake -B build/Debug -G Ninja -DCMAKE_TOOLCHAIN_FILE=cmake/gcc-arm-none-eabi.cmake -DCMAKE_BUILD_TYPE=Debug
cmake --build build/Debug
```

成功后输出 `build/Debug/32H723.elf`，并打印内存占用。当前 Debug 构建约为：

```text
FLASH   91616 B / 1 MB   ≈ 8.7%
DTCM    23224 B / 128 KB ≈ 17.7%
RAM_D3    212 B / 16 KB  ≈ 1.3%
```

Release 版把 `Debug` 换成 `Release`（-Os 优化）。

CLion 用户：直接打开工程目录，CMake Profile 会自动识别 Debug/Release 预设，点构建即可。

### 4. 烧录（ST-LINK + OpenOCD）

使用现成的 OpenOCD 配置文件：

```text
E:\env\openocd\scripts\stm32h723-stlink.cfg
```

该文件已经 `source interface/stlink.cfg` 和 `target/stm32h7x.cfg`，适用于 STM32H723 单核单 bank，
不需要再额外设置 `DUAL_CORE` / `DUAL_BANK`。

在工程根目录，PowerShell 执行：

```powershell
& "E:\env\openocd\bin\openocd.exe" `
  -s "E:\env\openocd\share\openocd\scripts" `
  -f "E:\env\openocd\scripts\stm32h723-stlink.cfg" `
  -c "program build/Debug/32H723.elf verify reset exit"
```

如果 `openocd` 已经在 PATH 中，也可以写成：

```bash
openocd -s "E:/env/openocd/share/openocd/scripts" \
        -f "E:/env/openocd/scripts/stm32h723-stlink.cfg" \
        -c "program build/Debug/32H723.elf verify reset exit"
```

说明：

- `-f` 指定的是本工程使用的 STM32H723 + ST-LINK 配置文件；
- `-s` 是 OpenOCD 标准脚本搜索路径，配置文件里的 `interface/stlink.cfg` 和 `target/stm32h7x.cfg` 会从该目录查找；
- `program ... verify reset exit` 表示烧录 ELF、校验、复位并退出；
- 烧录前需要先编译生成 `build/Debug/32H723.elf`；
- 板载 Type-C 口即 ST-LINK（DM-MC-Board02），无需额外调试器；
- 如果换到另一台电脑，把上面路径改成该机器的 OpenOCD 和 cfg 实际路径；
- 如果使用克隆版 ST-LINK 连接不稳定，可以取消配置文件第 19 行 `adapter speed 1000` 的注释后再试。

只启动 GDB Server、不立即烧录时：

```powershell
& "E:\env\openocd\bin\openocd.exe" -s "E:\env\openocd\share\openocd\scripts" -f "E:\env\openocd\scripts\stm32h723-stlink.cfg"
```

然后 GDB 连接 `target extended-remote :3333`。

### 修改外设配置（可选，需要 CubeMX）

用 CubeMX 打开根目录 `32H723.ioc`，改完 GENERATE CODE 即可。注意两点：

1. **手写代码只放在 `/* USER CODE BEGIN */ ... /* USER CODE END */` 区内**，区外内容会被重新生成覆盖。
2. CubeMX 可能重新生成链接脚本。**仓库版 `STM32H723xG_flash.ld` 含 `.sram4_dma` 段，被覆盖后所有 DMA 接收失效**（链接报错或收不到数据）。重新生成后检查该段是否还在，丢了就从 git 恢复。

## 快速上手

### 使用电机控制模块

```c
#include "motor_control.h"

motor_control_init();              // 只调用一次

uint32_t tick = osKernelGetTickCount();
for (;;)
{
    motor_control_update();        // 1 ms 调用一次，内部会调用 dr16_update()
    tick += 1U;
    osDelayUntil(tick);
}
```

不需要在外部再次调用 `dr16_update()`。

### 读取遥控器

```c
#include "dr16.h"

dr16_state_t rc;
if (dr16_get_state(&rc)) {            // false = 离线（>100 ms 无帧），应停机
    float norm = rc.ch1 / 660.0f;     // 右摇杆垂直 -1~1，中位 0
    if (rc.sw_right == DR16_SW_UP) { /* 右拨杆上位 */ }
}
```

注意：`dr16_update()` 已经由 `motor_control_update()` 周期调用。如果单独使用 DR16、不经过 `motor_control`，需要自己周期调用 `dr16_update()`。

### 控制 GM6020（电流模式）

```c
#include "gm6020.h"

gm6020_group_t g1;
gm6020_t       m1;

gm6020_group_init(&g1, 0, true);   // 组0 = ID1~4，true = 电流模式(0x1FE)
gm6020_init(&m1, 1, &g1);          // 电机 ID 1

gm6020_set_current(&m1, 0.5f);     // 目标 0.5A（量程 ±3A）
gm6020_flush(&m1);                 // 整组打包发送

// 反馈由 CAN 回调自动解析：
float rpm  = m1.speed_rpm;         // 转速
float ang  = m1.ecd * 6.2832f / 8192.0f;  // 单圈角度 rad
```

反馈超时判断需要同时检查 `m1.online` 和 `m1.last_rx_tick`。

### 速度环（`motor_control.c` 内部）

```c
PID_Init(&speed_pid, 0.01f, 0.0001f, 0.0f, /*out_max*/1.0f, /*int_max*/500.0f);

float curr = PID_Calc(&speed_pid, target_rpm, (float)m1.speed_rpm);
gm6020_set_current(&m1, curr);
gm6020_flush(&m1);
```

实际控制中不要绕过 `motor_control` 直接写电流，否则会破坏使能、遥控器失联和反馈超时保护。

### 姿态与 VOFA

```c
attitude_init();

for (;;)
{
    attitude_update();                 // 1 kHz
    tick += 1U;
    osDelayUntil(tick);
}
```

在另一个任务中读取：

```c
attitude_t att;
attitude_get(&att);

Vofa_FireWater("%.2f,%.2f,%.2f\r\n", att.roll, att.pitch, att.yaw);
```

当前工程实际输出的是 `attitudeOutTask` 中的 9 通道格式，而不是上面的 3 通道示例。

## 已知事项 

- [ ] `Command_GetCommand()` 尚无调用方：串口指令已能入队，需要在任务里周期取出并映射到控制目标；
- [ ] 位置环代码已写好但注释中（`defaultTask` 的旧代码）；
- [ ] `bsp_can.c` 接收回调一次只取一帧，总线高负载时可能丢帧，建议改成 while 取空 FIFO；
- [ ] `command.c` 长度字节无下限校验，恶意/损坏帧（length < 4）可能导致解析死循环；
- [ ] `Vofa_FireWater()` 使用静态缓冲区和 DMA，未检查上一帧是否发送完成；
- [ ] 达妙 DM-J4310P 驱动待实现；
- [ ] 无磁力计时 yaw 会缓慢漂移，长时间运行需要磁力计或零偏校准；
- [ ] 速度环参数、姿态参数和 LED 初始化红灯仍需按实机调试确认。

## 许可

HAL 库与 FreeRTOS 分别遵循 ST BSD-3-Clause 与 MIT 许可；应用代码许可由仓库维护者指定。
