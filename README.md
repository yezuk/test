# 32H723 电机控制工程

基于 **DM-MC-Board02** 开发板（STM32H723VGT6，Cortex-M7 @ 550MHz）的电机控制固件，
使用 **FreeRTOS + STM32 HAL + CMake/Ninja** 构建，当前实现 GM6020 云台电机的电流模式闭环控制，
并集成 DR16 遥控器接收、BMI088 惯导、上位机串口指令等驱动。

## 功能一览

| 模块 | 文件 | 功能 | 状态 |
|------|------|------|------|
| GM6020 电机驱动 | `components/Src/gm6020.c` | FDCAN 控制大疆 GM6020 电机，电压/电流双模式，分组组帧（一帧带 4 电机），反馈解析（角度/转速/电流/温度） | ✅ 可用，电流模式速度环已跑通 |
| DR16 遥控器驱动 | `components/Src/dr16.c` | UART5 + DMA 循环接收，18 字节帧解析（摇杆/拨杆/拨轮/鼠标/键盘），自动同步、离线保护（100ms 超时） | ✅ 可用，尚未接入控制目标 |
| 串口指令链路 | `bsp/Src/uart.c` + `components/Src/command.c` | USART10 + DMA 接收，数据入环形队列，`Command_GetCommand()` 按 0xAA 包头+长度+校验和提取指令 | ⚠️ 接收/入队已通，指令解析尚无调用方 |
| BMI088 惯导 | `bsp/Src/bsp_imu.c` | SPI2 读取三轴加速度（g）与角速度（°/s），自检 ID、量程/带宽配置 | ✅ 可用 |
| PID 控制器 | `app/Src/pid.c` | 位置式 PID，输出限幅 + 积分限幅，在线改参数 | ✅ 可用 |
| WS2812 灯珠 | `bsp/Src/ws2812_h723.c` | SPI 3bit 编码驱动单灯珠，亮度/颜色控制 | ✅ 可用 |
| 蜂鸣器 | `bsp/buzzer/buzzer.c` | TIM12 PWM 报警音 | ✅ 可用 |
| CAN 底层 | `bsp/Src/bsp_can.c` | FDCAN1 经典 CAN 1Mbps，发送 + 接收回调注册 | ✅ 可用 |
| 达妙 DM-J4310P | `components/Src/DMj430p.c` | 达妙电机驱动 | 🚧 占位，未实现 |

## 硬件资源占用

| 外设 | 引脚 | 用途 | 参数 |
|------|------|------|------|
| FDCAN1 | PA11(RX) / PA12(TX) | GM6020 电机总线 | 经典 CAN，1Mbps，采样点 80% |
| UART5 | PC12(TX) / PD2(RX) | DR16 接收机（DBUS） | 100000bps 8E1，驱动初始化时自动改写校验位 |
| USART10 | PE2(RX) / PE3(TX) | 上位机指令 | 115200bps 8N1 |
| SPI2 | CS: PC0(加速度) / PC3(陀螺) | BMI088 | ±6g / ±2000°/s |
| SPI6 | — | WS2812 灯珠 | 3.125Mbps，3bit 编码 |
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
app/             应用算法：PID
cmake/           工具链文件 + CubeMX 生成源清单
Drivers/         ST HAL 库（已随仓库分发）
Middlewares/     FreeRTOS 内核（已随仓库分发）
```

FreeRTOS 任务（`Core/Src/freertos.c`）：

- **defaultTask**（Normal 优先级，1ms 周期）：调用 `dr16_update()` 解析遥控器数据；位置环代码已写好但注释中
- **myTask02**（Low 优先级，1ms 周期）：GM6020 速度环，`PID_Calc` → `gm6020_set_current` → `gm6020_flush`

### 内存布局（重要，移植时勿删）

本工程 `.data/.bss` 默认链接在 **DTCM**（0x20000000），**DMA1/DMA2 无法访问 DTCM**。
所有 DMA 缓冲必须通过 `__attribute__((section(".sram4_dma")))` 放入 SRAM4（0x38000000，D3 域），
链接脚本 `STM32H723xG_flash.ld` 已定义 `.sram4_dma >RAM_D3` 输出段。
读取 DMA 缓冲前需调用 `SCB_InvalidateDCache_by_Addr()`（DCache 未开启时无副作用）。
新增 DMA 外设时照此办理，否则表现为"DMA 收不到数据/全 0"。

## 在另一台电脑上构建

仓库已包含全部依赖源码：`Drivers/`（ST HAL 库）、`Middlewares/`（FreeRTOS 内核）、
`32H723.ioc`（CubeMX 工程文件）。**clone 后装好工具链即可直接编译，无需 CubeMX 生成任何代码。**
CubeMX 仅在需要修改外设/时钟配置时才用得上（打开根目录的 `.ioc` 即可）。

### 1. 安装工具（Windows / Linux / macOS 通用）

| 工具 | 版本要求 | 说明 |
|------|----------|------|
| arm-none-eabi-gcc | ≥ 10（推荐 12 以上） | [Arm GNU Toolchain 官网](https://developer.arm.com/downloads/-/arm-gnu-toolchain-downloads)下载，安装时勾选"Add path to environment"，装完 `arm-none-eabi-gcc --version` 能输出版本即 OK |
| CMake | ≥ 3.22 | [cmake.org](https://cmake.org/download/) |
| Ninja | 任意较新版 | [GitHub Releases](https://github.com/ninja-build/ninja/releases) 下载单文件，放进 PATH |
| STM32CubeMX | ≥ 6.x（可选） | [ST 官网](https://www.st.com/en/development-tools/stm32cubemx.html)，仅修改外设/时钟配置时需要，编译不需要 |
| STM32CubeProgrammer | 任意 | 烧录用；或用 OpenOCD / pyocd |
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

成功后输出 `build/Debug/32H723.elf`，并打印内存占用（FLASH ≈ 7%，DTCM ≈ 17%，RAM_D3 ≈ 1.4%）。
Release 版把 `Debug` 换成 `Release`（-Os 优化）。

CLion 用户：直接打开工程目录，CMake Profile 会自动识别 Debug/Release 预设，点构建即可。

### 4. 烧录

**STM32CubeProgrammer（推荐，配 ST-LINK）**：

```bash
# 命令行方式（CubeProgrammer 的 bin 目录需在 PATH）
STM32_Programmer_CLI -c port=SWD -w build/Debug/32H723.elf -rst
```

或图形界面连接 ST-LINK → 选 elf → Download。

**OpenOCD**：

```bash
openocd -f interface/stlink.cfg -f target/stm32h7x.cfg \
        -c "program build/Debug/32H723.elf verify reset exit"
```

板载 Type-C 口即 ST-LINK（DM-MC-Board02），无需额外调试器。

### 修改外设配置（可选，需要 CubeMX）

用 CubeMX 打开根目录 `32H723.ioc`，改完 GENERATE CODE 即可。注意两点：

1. **手写代码只放在 `/* USER CODE BEGIN */ ... /* USER CODE END */` 区内**，区外内容会被重新生成覆盖。
2. CubeMX 可能重新生成链接脚本。**仓库版 `STM32H723xG_flash.ld` 含 `.sram4_dma` 段，被覆盖后所有 DMA 接收失效**（链接报错或收不到数据）。重新生成后检查该段是否还在，丢了就从 git 恢复。

## 快速上手示例

### 读取遥控器

```c
#include "dr16.h"

dr16_state_t rc;
if (dr16_get_state(&rc)) {            // false = 离线（>100ms 无帧），应停机
    float norm = rc.ch1 / 660.0f;     // 右摇杆垂直 -1~1，中位 0
    if (rc.sw_right == DR16_SW_UP) { /* 右拨杆上位 */ }
}
// dr16_init() 已在 main.c 调用，dr16_update() 已在 defaultTask 周期调用
```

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

### 速度环（freertos.c 中的现行实现）

```c
PID_Init(&spd_pid, 0.01f, 0.001f, 0.0f, /*out_max*/1.0f, /*int_max*/500.0f);
float curr = PID_Calc(&spd_pid, target_rpm, (float)m1.speed_rpm);
gm6020_set_current(&m1, curr);
gm6020_flush(&m1);
```

## 已知事项 / 路线图

- [ ] `Command_GetCommand()` 尚无调用方：串口指令已能入队，需要在任务里周期取出并映射到控制目标
- [ ] 遥控器数据未接入控制：`myTask02` 目前跑固定 60rpm，摇杆→目标转速映射待定（建议加死区 ±30、目标斜坡、拨杆使能）
- [ ] `bsp_can.c` 接收回调一次只取一帧，总线高负载时可能丢帧，建议改成 while 取空 FIFO
- [ ] GM6020 无离线保护：电机失联后 `speed_rpm` 保持旧值，闭环会持续输出，建议加反馈超时归零
- [ ] `command.c` 长度字节无下限校验，恶意/损坏帧（length < 4）可能导致解析死循环
- [ ] 位置环代码已写好但注释中（defaultTask）
- [ ] 达妙 DM-J4310P 驱动待实现

## 许可

HAL 库与 FreeRTOS 分别遵循 ST BSD-3-Clause 与 MIT 许可；应用代码许可由仓库维护者指定。