/**
 * @file    dr16.c
 * @brief   大疆 DR16 遥控器接收驱动（DBUS 协议，DM-MC-Board02 / UART5）
 *
 * 协议要点：
 *   - 100000bps、8 数据位、偶校验、1 停止位（8E1），反相 TTL 电平，
 *     DM-MC-Board02 板载反相电路，接收机直接插 UART5 口即可；
 *   - 遥控器与接收机对频后，每 14ms 发一帧 18 字节，帧间有空闲间隔；
 *   - 通道为 11bit 小端拼接：中位 1024，满行程 ±660。
 *
 * 数据流：
 *   UART5 RX --DMA循环--> dma_rx_buf(SRAM4) --IDLE中断--> frame_buf
 *   --dr16_update()--> state --dr16_get_state()--> 上层应用
 *
 * 上层只用 dr16_init / dr16_update / dr16_get_state 三个接口，
 * 不接触原始数据包。
 */
#include "dr16.h"
#include "usart.h"
#include <string.h>

#define DR16_FRAME_LEN    18u     /* DBUS 一帧字节数 */
#define DR16_CH_CENTER    1024    /* 摇杆/拨轮中位原始值 */
#define DR16_CH_MAX       660     /* 满行程偏移，超出视为坏帧 */
#define DR16_OFFLINE_MS   100u    /* 超过该时间无有效帧判为离线 */

/* DMA 落地缓冲必须放 SRAM4：本工程 .bss 默认在 DTCM，DMA1 不可达。
   32 字节对齐配合 DCache 行维护（DCache 未开启时无副作用） */
__attribute__((section(".sram4_dma"), aligned(32)))
static uint8_t dma_rx_buf[DR16_FRAME_LEN];

/* IDLE 中断把整帧拷到这里，dr16_update() 再取走解析 */
static uint8_t  frame_buf[DR16_FRAME_LEN];
static volatile bool     frame_ready;
static volatile uint32_t frame_tick;

static dr16_state_t state;
static bool         online;

/* ---------------- 帧解析 ---------------- */

/* 从字节流第 bitpos 位起取一个 11bit 通道（小端），减去中位。
   4 路摇杆在 b[0..5] 内按 11bit 连续排布（共 44bit），其中 ch2 跨
   b2/b3/b4 三个字节，故用 64bit 位流统一提取，避免逐通道拼字节出错 */
static int16_t dr16_channel(const uint8_t *b, uint8_t bitpos)
{
    uint64_t v = 0;
    for (uint8_t i = 0; i < 6u; i++) {
        v |= (uint64_t)b[i] << (8u * i);
    }
    return (int16_t)((v >> bitpos) & 0x07FFu) - DR16_CH_CENTER;
}

/* 摇杆/拨轮范围校验：坏帧（干扰、错位的字节流）直接丢弃 */
static bool dr16_frame_valid(const dr16_state_t *s)
{
    const int16_t ch[5] = { s->ch0, s->ch1, s->ch2, s->ch3, s->wheel };
    for (uint8_t i = 0; i < 5u; i++) {
        if (ch[i] > DR16_CH_MAX || ch[i] < -DR16_CH_MAX) {
            return false;
        }
    }
    return true;
}

/* 解析一帧 18 字节。字节布局（大疆 DR16 手册）：
   [0..5]  4 路摇杆，各 11bit 连续拼接
   [5]     bit7:6=左拨杆  bit5:4=右拨杆（上1 下2 中3）
   [6..11] 鼠标 x/y/z 速度（int16 小端）
   [12..13] 鼠标左/右键
   [14..15] 键盘位掩码
   [16..17] 拨轮（11bit，中位 1024） */
static void dr16_parse(const uint8_t *b, dr16_state_t *s)
{
    s->ch0 = dr16_channel(b, 0);
    s->ch1 = dr16_channel(b, 11);
    s->ch2 = dr16_channel(b, 22);
    s->ch3 = dr16_channel(b, 33);

    s->sw_left  = (dr16_sw_t)((b[5] >> 6) & 0x03u);
    s->sw_right = (dr16_sw_t)((b[5] >> 4) & 0x03u);

    s->mouse_x = (int16_t)(b[6]  | ((uint16_t)b[7]  << 8));
    s->mouse_y = (int16_t)(b[8]  | ((uint16_t)b[9]  << 8));
    s->mouse_z = (int16_t)(b[10] | ((uint16_t)b[11] << 8));
    s->mouse_l = b[12];
    s->mouse_r = b[13];

    s->key   = (uint16_t)(b[14] | ((uint16_t)b[15] << 8));
    s->wheel = (int16_t)((b[16] | ((uint16_t)b[17] << 8)) & 0x07FFu) - DR16_CH_CENTER;
}

/* ---------------- 接收 ---------------- */

/* UART5 接收事件处理（IDLE / DMA 完成），由 bsp/uart.c 的
   HAL_UARTEx_RxEventCallback 分发进来（HAL 注册回调未开启，
   全工程只有一个弱回调实现，按句柄分发） */
void dr16_rx_event(UART_HandleTypeDef *huart, uint16_t size)
{
    /* DCache 开启时先失效缓存行，确保读到 DMA 写入的新字节 */
    SCB_InvalidateDCache_by_Addr((uint32_t *)dma_rx_buf, (int32_t)sizeof(dma_rx_buf));

    /* 循环 DMA + 帧间空闲：一次事件通常正好是一整帧。
       长度不符说明字节流错位，丢弃，等下一帧重新对齐 */
    if (size == DR16_FRAME_LEN) {
        memcpy(frame_buf, dma_rx_buf, DR16_FRAME_LEN);
        frame_tick  = HAL_GetTick();
        frame_ready = true;
    }

    /* 重新挂接收（复位 DMA 计数与缓冲位置，与 bsp_uart_rx_init 同一写法） */
    HAL_UARTEx_ReceiveToIdle_DMA(huart, dma_rx_buf, DR16_FRAME_LEN);
    __HAL_DMA_DISABLE_IT(huart->hdmarx, DMA_IT_HT);
}

/* ---------------- 对外接口 ---------------- */

void dr16_init(void)
{
    /* DBUS 为 8E1：CubeMX 默认生成 8N1，这里改写校验位后重新初始化。
       100000 波特率已由 MX_UART5_Init 配置；8 数据位+偶校验时
       HAL 自动按 9bit 字长（含校验位）设置 */
    huart5.Init.Parity = UART_PARITY_EVEN;
    if (HAL_UART_Init(&huart5) != HAL_OK) {
        return;
    }

    HAL_UARTEx_ReceiveToIdle_DMA(&huart5, dma_rx_buf, DR16_FRAME_LEN);
    __HAL_DMA_DISABLE_IT(huart5.hdmarx, DMA_IT_HT);
}

void dr16_update(void)
{
    /* 取走最新一帧（关中断保护拷贝，临界区仅几微秒） */
    uint8_t buf[DR16_FRAME_LEN];
    bool    have;

    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    have = frame_ready;
    if (have) {
        memcpy(buf, frame_buf, DR16_FRAME_LEN);
        frame_ready = false;
    }
    __set_PRIMASK(primask);

    if (have) {
        dr16_state_t s;
        dr16_parse(buf, &s);
        if (dr16_frame_valid(&s)) {
            state  = s;
            online = true;
        }
    }

    /* 离线判定：超时未收到有效帧（遥控器关机/失联/接收机掉线） */
    if (online && (HAL_GetTick() - frame_tick) > DR16_OFFLINE_MS) {
        online = false;
    }
}

bool dr16_get_state(dr16_state_t *out)
{
    if (out == NULL) {
        return false;
    }
    if (!online) {
        memset(out, 0, sizeof(*out));
        return false;
    }
    *out = state;
    return true;
}
