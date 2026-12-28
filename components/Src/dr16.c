//
// Created by shengye on 2026/12/28.
// DR16 接收机驱动实现
//
// 接收链路：UART5(100000 8E1) -> DMA1_Stream2 循环模式 -> 环形缓冲
// dr16_update() 周期取增量字节 -> 滑动窗口找合法帧 -> 解析到状态快照
//
// 注意：DMA 缓冲区必须放 DMA1 可访问的内存。
// 本工程 .bss 默认在 DTCM（DMA1 不可达），因此这里用独立段放 SRAM4(D3)，
// 链接脚本已加 .sram4_dma >RAM_D3。
// SRAM4 所在 MPU 子区被禁用，走默认内存属性（DCache 开启时可能可缓存），
// 故每次读 DMA 缓冲前做 DCache invalidate；DCache 未开启时该操作无副作用。
//

#include "../Inc/dr16.h"
#include "usart.h"
#include <string.h>

/* DMA 接收缓冲：2 帧余量，SRAM4，32 字节对齐 */
#define DR16_DMA_BUF_LEN  (DR16_FRAME_LEN * 2u)
__attribute__((section(".sram4_dma"), aligned(32)))
static uint8_t dma_buf[DR16_DMA_BUF_LEN];

static dr16_state_t s_state;          /* 最新状态（中断外解析，读取时短暂关中断拷贝） */
static uint16_t     s_old_pos;        /* 上次读到的 DMA 写位置 */
static uint8_t      s_win[DR16_FRAME_LEN]; /* 滑动窗口 */
static uint8_t      s_win_cnt;        /* 窗口内已有字节数 */
static bool         s_started;

/* ---- 帧合法性校验：DR16 各字段取值范围 ---- */
static bool frame_valid(const uint8_t *p)
{
    /* 通道 0~3：11bit，中心 1024，范围 364~1684 */
    uint16_t ch[4];
    ch[0] = (uint16_t)((p[0] | (p[1] << 8)) & 0x07FF);
    ch[1] = (uint16_t)(((p[1] >> 3) | (p[2] << 5)) & 0x07FF);
    ch[2] = (uint16_t)(((p[2] >> 6) | (p[3] << 2) | (p[4] << 10)) & 0x07FF);
    ch[3] = (uint16_t)(((p[4] >> 1) | (p[5] << 7)) & 0x07FF);
    for (int i = 0; i < 4; i++) {
        if (ch[i] < 364u || ch[i] > 1684u) return false;
    }
    /* 拨杆 S1/S2：只允许 1/2/3 */
    uint8_t s1 = (uint8_t)((p[5] >> 4) & 0x03);
    uint8_t s2 = (uint8_t)(((p[5] >> 4) & 0x0C) >> 2);
    if (s1 < 1u || s1 > 3u || s2 < 1u || s2 > 3u) return false;
    /* 拨轮：11bit，同样限幅 */
    uint16_t wheel = (uint16_t)((p[16] | (p[17] << 8)) & 0x07FF);
    if (wheel < 364u || wheel > 1684u) return false;
    return true;
}

/* ---- 解析一帧到临时状态 ---- */
static void frame_parse(const uint8_t *p, dr16_state_t *out)
{
    out->ch0 = (int16_t)((p[0] | (p[1] << 8)) & 0x07FF) - 1024;
    out->ch1 = (int16_t)(((p[1] >> 3) | (p[2] << 5)) & 0x07FF) - 1024;
    out->ch2 = (int16_t)(((p[2] >> 6) | (p[3] << 2) | (p[4] << 10)) & 0x07FF) - 1024;
    out->ch3 = (int16_t)(((p[4] >> 1) | (p[5] << 7)) & 0x07FF) - 1024;

    out->sw_right = (dr16_sw_t)((p[5] >> 4) & 0x03);
    out->sw_left  = (dr16_sw_t)(((p[5] >> 4) & 0x0C) >> 2);

    out->mouse_x = (int16_t)(p[6] | (p[7] << 8));
    out->mouse_y = (int16_t)(p[8] | (p[9] << 8));
    out->mouse_z = (int16_t)(p[10] | (p[11] << 8));
    out->mouse_l = p[12] != 0u;
    out->mouse_r = p[13] != 0u;

    out->key = (uint16_t)(p[14] | (p[15] << 8));

    out->wheel = (int16_t)((p[16] | (p[17] << 8)) & 0x07FF) - 1024;
}

int dr16_init(void)
{
    /* DR16 是 8 数据位 + 偶校验；CubeMX 常配成 8N1，这里纠正为 9B 字长含校验（8E1） */
    if (huart5.Init.WordLength != UART_WORDLENGTH_9B ||
        huart5.Init.Parity != UART_PARITY_EVEN) {
        huart5.Init.WordLength = UART_WORDLENGTH_9B;
        huart5.Init.Parity     = UART_PARITY_EVEN;
        if (HAL_UART_Init(&huart5) != HAL_OK) return -1;
    }

    memset(&s_state, 0, sizeof(s_state));
    s_state.sw_left  = DR16_SW_MID;
    s_state.sw_right = DR16_SW_MID;
    s_old_pos = 0;
    s_win_cnt = 0;

    if (HAL_UARTEx_ReceiveToIdle_DMA(&huart5, dma_buf, DR16_DMA_BUF_LEN) != HAL_OK) {
        return -1;
    }
    /* 循环 DMA 下不需要半满/空闲回调，关掉减少中断 */
    __HAL_DMA_DISABLE_IT(huart5.hdmarx, DMA_IT_HT);
    __HAL_UART_DISABLE_IT(&huart5, UART_IT_IDLE);

    s_started = true;
    return 0;
}

/* 从 DMA 环形缓冲取出新增字节，喂入滑动窗口逐字节找帧 */
static void feed_bytes(void)
{
    uint16_t pos = (uint16_t)(DR16_DMA_BUF_LEN -
                              __HAL_DMA_GET_COUNTER(huart5.hdmarx));
    if (pos >= DR16_DMA_BUF_LEN) pos = 0;

    if (pos != s_old_pos) {
        /* 若 DCache 开启，先失效缓冲对应缓存行，确保读到 DMA 写入的新字节 */
        SCB_InvalidateDCache_by_Addr((uint32_t *)dma_buf, (int32_t)DR16_DMA_BUF_LEN);
    }

    while (pos != s_old_pos) {
        uint8_t b = dma_buf[s_old_pos];
        s_old_pos = (uint16_t)((s_old_pos + 1u) % DR16_DMA_BUF_LEN);

        /* 滑动窗口：前移一格，尾部放新字节 */
        if (s_win_cnt < DR16_FRAME_LEN) {
            s_win[s_win_cnt++] = b;
        } else {
            memmove(&s_win[0], &s_win[1], DR16_FRAME_LEN - 1u);
            s_win[DR16_FRAME_LEN - 1u] = b;
        }

        if (s_win_cnt == DR16_FRAME_LEN && frame_valid(s_win)) {
            dr16_state_t tmp;
            frame_parse(s_win, &tmp);
            tmp.last_ms   = HAL_GetTick();
            tmp.frame_cnt = s_state.frame_cnt + 1u;
            tmp.online    = true;

            uint32_t primask = __get_PRIMASK();
            __disable_irq();
            s_state = tmp;
            if (primask == 0u) __enable_irq();

            /* 对齐成功：清窗口重新攒一帧，避免同一帧被重复计入 */
            s_win_cnt = 0;
        }
    }
}

void dr16_update(void)
{
    if (!s_started) return;

    feed_bytes();

    /* 离线判定：超时未收到有效帧 */
    if (s_state.online &&
        (HAL_GetTick() - s_state.last_ms) > DR16_OFFLINE_MS) {
        uint32_t primask = __get_PRIMASK();
        __disable_irq();
        memset(&s_state, 0, sizeof(s_state));
        s_state.sw_left  = DR16_SW_MID;
        s_state.sw_right = DR16_SW_MID;
        if (primask == 0u) __enable_irq();
    }
}

bool dr16_get_state(dr16_state_t *out)
{
    if (out == NULL) return false;
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    *out = s_state;
    if (primask == 0u) __enable_irq();
    return out->online;
}

bool dr16_is_online(void)
{
    return s_state.online;
}

int16_t dr16_get_ch(uint8_t idx)
{
    if (!s_state.online || idx > 3u) return 0;
    switch (idx) {
        case 0: return s_state.ch0;
        case 1: return s_state.ch1;
        case 2: return s_state.ch2;
        default: return s_state.ch3;
    }
}

dr16_sw_t dr16_get_sw_left(void)
{
    return s_state.online ? s_state.sw_left : DR16_SW_MID;
}

dr16_sw_t dr16_get_sw_right(void)
{
    return s_state.online ? s_state.sw_right : DR16_SW_MID;
}

bool dr16_key_pressed(uint8_t bit)
{
    if (!s_state.online || bit > 15u) return false;
    return (s_state.key & (uint16_t)(1u << bit)) != 0u;
}