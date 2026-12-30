#ifndef INC_32H723_DR16_H
#define INC_32H723_DR16_H

#include <stdbool.h>
#include <stdint.h>

/* 拨杆档位（原始编码：上=1 下=2 中=3，见 dr16.c 帧解析） */
typedef enum {
    DR16_SW_UP   = 1,
    DR16_SW_DOWN = 2,
    DR16_SW_MID  = 3,
} dr16_sw_t;

/* 遥控器解析结果。上层只读本结构，不接触原始 18 字节数据包。
   摇杆/拨轮：中位 0，满行程约 ±660（归一化可除以 660.0f） */
typedef struct {
    /* 摇杆 */
    int16_t ch0;        /* 右摇杆 水平：右正左负 */
    int16_t ch1;        /* 右摇杆 垂直：上正下负 */
    int16_t ch2;        /* 左摇杆 水平：右正左负 */
    int16_t ch3;        /* 左摇杆 垂直：上正下负 */
    /* 拨杆 */
    dr16_sw_t sw_left;  /* 左拨杆（S2） */
    dr16_sw_t sw_right; /* 右拨杆（S1） */
    /* 拨轮（遥控器左侧） */
    int16_t wheel;
    /* 鼠标（遥控器接 PC、用 RoboMaster 客户端时有效） */
    int16_t mouse_x;    /* X 轴速度 */
    int16_t mouse_y;    /* Y 轴速度 */
    int16_t mouse_z;    /* Z 轴速度 */
    uint8_t mouse_l;    /* 左键 0/1 */
    uint8_t mouse_r;    /* 右键 0/1 */
    /* 键盘：位掩码，bit0=W bit1=S bit2=A bit3=D bit4=Shift
       bit5=Ctrl bit6=Q bit7=E bit8=R bit9=F bit10=G
       bit11=Z bit12=X bit13=C bit14=V bit15=B，可多键同按 */
    uint16_t key;
} dr16_state_t;

/* 初始化：把 UART5 改为 DBUS 参数（100000bps 8E1）并启动 DMA 循环接收。
   在 MX_UART5_Init() 之后调用一次（main.c 已调用） */
void dr16_init(void);

/* 周期调用（建议 1~10ms）：从 DMA 缓冲同步并解析帧、更新离线状态 */
void dr16_update(void);

/* 读取最新遥控器状态：true=在线（100ms 内有有效帧）；
   false=离线，*out 被清零，上层应进入安全状态（如停机） */
bool dr16_get_state(dr16_state_t *out);

#endif //INC_32H723_DR16_H
