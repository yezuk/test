
#include "../Inc/gm6020.h"
#include <string.h>

//大端写 16 位（内）
static void put_be16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v >> 8);
    p[1] = (uint8_t)(v & 0xFF);
}

// 大端读 16 位（内）
static uint16_t get_be16(const uint8_t *p)
{
    return (uint16_t)(((uint16_t)p[0] << 8) | p[1]);
}
//组初始化
void gm6020_group_init(gm6020_group_t *g, uint8_t group_no, bool current_mode)
{
    if (g == NULL) return;
    memset(g, 0, sizeof(*g));
    g->current_mode = current_mode;

    if (current_mode) {
        g->tx_id = (group_no == 0) ? GM6020_TX_ID_CURR_G1 : GM6020_TX_ID_CURR_G2;
    } else {
        g->tx_id = (group_no == 0) ? GM6020_TX_ID_VOLT_G1 : GM6020_TX_ID_VOLT_G2;
    }
}


static gm6020_t *g_motors[8];
// 电机初始化并绑定到组的槽位
int gm6020_init(gm6020_t *m, uint8_t id, gm6020_group_t *g)
{
    if (m == NULL || g == NULL) return -1;
    if (id < GM6020_ID_MIN || id > GM6020_ID_MAX) return -1;

    uint8_t slot = (id <= 4) ? (uint8_t)(id - 1) : (uint8_t)(id - 5);

    // 校验组与ID是否匹配
    uint32_t volt_id = (id <= 4) ? GM6020_TX_ID_VOLT_G1 : GM6020_TX_ID_VOLT_G2;
    uint32_t curr_id = (id <= 4) ? GM6020_TX_ID_CURR_G1 : GM6020_TX_ID_CURR_G2;
    if (g->tx_id != volt_id && g->tx_id != curr_id) return -1;

    if (g->slot[slot] != NULL && g->slot[slot] != m) return -1;

    memset(m, 0, sizeof(*m));
    m->id    = id;
    m->group = g;
    m->slot  = slot;

    g->slot[slot] = m; // 把电机指针挂到组的槽位里
    g_motors[id] = m;
    return 0;
}

//设电压目标：电压(V) 24v满
void gm6020_set_voltage(gm6020_t *m, float voltage)
{
    if (m == NULL) return;

    float raw = voltage / GM6020_VOLT_MAX * GM6020_CMD_MAX;
    if (raw >  GM6020_CMD_MAX) raw =  GM6020_CMD_MAX;
    if (raw < -GM6020_CMD_MAX) raw = -GM6020_CMD_MAX;

    m->cmd_raw = (int16_t)raw;
}

void gm6020_set_current(gm6020_t *m, float current_a)
{
    if (m == NULL) return;
    float raw = current_a / GM6020_CURR_MAX * GM6020_CURR_CMD_MAX;
    if (raw >  GM6020_CURR_CMD_MAX) raw =  GM6020_CURR_CMD_MAX;
    if (raw < -GM6020_CURR_CMD_MAX) raw = -GM6020_CURR_CMD_MAX;
    m->cmd_raw = (int16_t)raw;
}

//把整组 4 个槽位打包成 8 字节大端发送
int gm6020_flush(gm6020_t *m)
{
    if (m == NULL || m->group == NULL) return -1;

    gm6020_group_t *g = m->group;
    uint8_t data[8];

    for (uint8_t i = 0; i < 4; i++)
    {
        int16_t raw = (g->slot[i] != NULL) ? g->slot[i]->cmd_raw : 0;
        put_be16(&data[i * 2], (uint16_t)raw);
    }

    return (BSP_CAN_Send(g->tx_id, data, 8) == HAL_OK) ? 0 : -1;
}

/*
 * 反馈帧：ID = 0x204 + 电机 ID，8 字节
 *   D0-D1: ecd（0~8191）机械角度
 *   D2-D3: speed（rpm，int16）
 *   D4-D5: current（int16 原始值）转矩电流
 *   D6   : temp（℃）
 *   反馈帧有效数据是 D0~D6，共 7 字节
 */
int gm6020_parse(gm6020_t *m, const can_frame_t *f)
{
    if (m == NULL || f == NULL) return -1;
    if (f->len < 7) return -1;
    if (f->id != (uint32_t)(GM6020_RX_ID_BASE + m->id)) return -1;   /* 不是我的帧 */

    m->ecd       = get_be16(&f->data[0]);
    m->speed_rpm = (int16_t)get_be16(&f->data[2]);
    m->current   = (int16_t)get_be16(&f->data[4]);
    m->temp      = f->data[6];
    m->online    = true;
    m->last_rx_tick = HAL_GetTick();
    return 0;
}



 void on_can_rx(can_frame_t *f)
{
    if (f->id >= GM6020_RX_ID_BASE + 1 && f->id <= GM6020_RX_ID_BASE + 7) {
        uint8_t id = (uint8_t)(f->id - GM6020_RX_ID_BASE);
        if (g_motors[id] != NULL) {
            gm6020_parse(g_motors[id], f);
        }
    }
}