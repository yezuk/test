//
// Created by shengye on 2026/12/24.
//

#include "../Inc/gm6020.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

typedef struct gm6020_group
{
    uint32_t tx_id;
    bool current_mode;

}gm6020_group_t;

void gm6020_group_init(gm6020_group_t *g,uint8_t group_no,bool current_mode)
/*group_no=1电压模式，=0电流模式*/
{
    if (g==NULL)return;
    memset(g,0,sizeof(*g));
    g->current_mode=current_mode;
    if (current_mode)
    {
        g->tx_id=(group_no==0)?0x1FE:0x2FE;
    }else{g->tx_id=(group_no==0)?0x1FF:0x2FF;}

};
void gm6020_init(motor_t *m, uint8_t id, gm6020_group_t *g, const motor_calib_t *calib)
{
        if (m == NULL || g == NULL) return -1;
        if (id < GM6020_ID_MIN || id > GM6020_ID_MAX) return -1;

        uint8_t slot = (id <= 4) ? (uint8_t)(id - 1) : (uint8_t)(id - 5);

        /* 校验组与 ID 匹配：1~4 号只能进第 1 组，5~7 号只能进第 2 组 */
        uint32_t volt_id = (id <= 4) ? GM6020_TX_ID_VOLT_G1 : GM6020_TX_ID_VOLT_G2;
        uint32_t curr_id = (id <= 4) ? GM6020_TX_ID_CURR_G1 : GM6020_TX_ID_CURR_G2;
        if (g->tx_id != volt_id && g->tx_id != curr_id) return -1;
        if (g->slot[slot] != NULL && g->slot[slot] != m) return -1;

        memset(m, 0, sizeof(*m));
        m->name  = "gm6020";
        m->type  = MOTOR_TYPE_GM6020;
        m->ops   = &gm6020_ops;
        m->group = g;
        m->slot  = slot;
        m->cmd.mode = MOTOR_MODE_STOP;
        if (calib != NULL) {
            m->calib = *calib;
        } else {
            m->calib.v_max = 24.0f;
            m->calib.i_max = 3.0f;
        }
        m->priv.gm6020.id = id;
        m->priv.gm6020.cmd_raw = 0;

        g->slot[slot] = m;
        motor_register(m);
        return 0;

}