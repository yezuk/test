
#ifndef INC_32H723_GM6020_H
#define INC_32H723_GM6020_H
#include <stdbool.h>
#include <stdint.h>

#endif //INC_32H723_GM6020_H

#define GM6020_TX_ID_VOLT_G1 0x1FF
#define GM6020_TX_ID_VOLT_G2 0x2FF
#define GM6020_TX_ID_CURR_G1 0x1FE
#define GM6020_TX_ID_CURR_G2 0x2FE
#define GM6020_RX_ID_BASE 0x204

typedef struct motor motor_t;

struct motor {
    const char        *name;
    motor_type_t       type;
    const motor_ops_t *ops;      /* 操作表 */
    motor_calib_t      calib;
    motor_cmd_t        cmd;
    motor_state_t      state;
    bool               dirty;
    uint32_t           tx_fail_cnt;
    motor_gm6020_group_t *group;
    uint8_t               slot;
};