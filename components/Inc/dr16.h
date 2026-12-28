//
// Created by shengye on 2026/12/28.
// DR16 接收机驱动（DR16 协议，DBUS 18 字节帧）
// 硬件：DM-MC-Board02 UART5 RX，100000 波特率 8E1（偶校验），信号已在板上反相
//

#ifndef INC_32H723_DR16_H
#define INC_32H723_DR16_H

#include "main.h"
#include <stdbool.h>
#include <stdint.h>

/* 一帧 18 字节，接收机每 14ms 发一帧 */
#define DR16_FRAME_LEN      18u
/* 超过该时间没有有效帧判为离线（约 7 帧周期） */
#define DR16_OFFLINE_MS     100u

/* 拨杆位置（协议原始编码：1=上 3=下 2=中） */
typedef enum {
    DR16_SW_UP   = 1,
    DR16_SW_DOWN = 3,
    DR16_SW_MID  = 2,
} dr16_sw_t;

/* 解析后的遥控器状态（工程单位，上层只读这里） */
typedef struct {
    /* 摇杆：中位 0，满行程约 ±660 */
    int16_t ch0;          /* 右摇杆 水平 */
    int16_t ch1;          /* 右摇杆 垂直 */
    int16_t ch2;          /* 左摇杆 水平 */
    int16_t ch3;          /* 左摇杆 垂直 */
    int16_t wheel;        /* 左顶部拨轮，中位 0，约 ±660 */

    dr16_sw_t sw_left;    /* 左拨杆 S2 */
    dr16_sw_t sw_right;   /* 右拨杆 S1 */

    /* 鼠标：原始计数值，两帧之间的增量 */
    int16_t mouse_x;
    int16_t mouse_y;
    int16_t mouse_z;
    bool    mouse_l;      /* 左键按下 */
    bool    mouse_r;      /* 右键按下 */

    /* 键盘按键位图，bit0=W bit1=S bit2=A bit3=D bit4=Shift
       bit5=Ctrl bit6=Q bit7=E bit8=R bit9=F bit10=G bit11=Z bit12=X bit13=C bit14=V bit15=B */
    uint16_t key;

    bool     online;      /* 数据新鲜且校验通过 */
    uint32_t frame_cnt;   /* 有效帧计数，可用于判断是否有新帧 */
    uint32_t last_ms;     /* 最近一帧的时间戳 HAL_GetTick() */
} dr16_state_t;

/* 初始化：校验串口参数（8E1）、清空状态、启动 DMA 循环接收。返回 0 成功 */
int  dr16_init(void);

/* 周期调用（建议 1~5ms 一次，任务里或定时器里都行）：
   从 DMA 环形缓冲取新字节、解析帧、更新状态、做离线判定 */
void dr16_update(void);

/* 上层取数据接口：拷贝一份当前状态快照。返回 online（false 时数据不可信，应让执行器回中/停机） */
bool dr16_get_state(dr16_state_t *out);

/* 便捷接口 */
bool dr16_is_online(void);
/* 取单个摇杆通道 0~3，离线时返回 0 */
int16_t dr16_get_ch(uint8_t idx);
/* 取拨杆，离线时返回 DR16_SW_MID */
dr16_sw_t dr16_get_sw_left(void);
dr16_sw_t dr16_get_sw_right(void);
/* 查询键盘某位是否按下（0~15），离线返回 false */
bool dr16_key_pressed(uint8_t bit);

#endif //INC_32H723_DR16_H