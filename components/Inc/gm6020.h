
#ifndef INC_32H723_GM6020_H
#define INC_32H723_GM6020_H

#include "bsp_can.h"
#include <stdbool.h>
#include <stdint.h>
//电机id
#define GM6020_ID_MIN          1
#define GM6020_ID_MAX          7

#define GM6020_TX_ID_VOLT_G1   0x1FF   // ID 1~4 电压模式
#define GM6020_TX_ID_VOLT_G2   0x2FF   // ID 5~7 电压模式
#define GM6020_TX_ID_CURR_G1   0x1FE   // ID 1~4 电流模式
#define GM6020_TX_ID_CURR_G2   0x2FE   // ID 5~7 电流模式
#define GM6020_RX_ID_BASE      0x204   // 反馈 ID = 0x204 + 电机 ID

#define GM6020_CMD_MAX         25000.0f
#define GM6020_VOLT_MAX        24.0f   // 电压满量程 V
#define GM6020_CURR_CMD_MAX  16384.0f
#define GM6020_CURR_MAX      3.0f

typedef struct gm6020      gm6020_t;
typedef struct gm6020_group gm6020_group_t;

// 组帧对象：一帧 CAN 覆盖 4 个槽位
struct gm6020_group {
    uint32_t   tx_id;          /* 本组控制帧 ID：0x1FF/0x2FF/0x1FE/0x2FE */
    bool       current_mode;   /* false=电压组，true=电流组 */
    gm6020_t  *slot[4];        /* 槽位 -> 电机对象，空槽发 0 */
};

struct gm6020 {
    uint8_t         id;
    gm6020_group_t *group;
    uint8_t         slot;        // 组内槽位 0~3
    int16_t         cmd_raw;     // 控制目标原始码 -25000~25000
    /* 反馈（原始码） */
    uint16_t        ecd;         // 编码器 0~8191 角度（未解算）
    int16_t         speed_rpm;   // 转速 rpm
    int16_t         current;     // 电流原始值
    uint8_t         temp;        // 温度 ℃
    bool            online;      // 是否收到过反馈
};

// 组初始化：group_no 0 = ID1~4，1 = ID5~7；current_mode false=电压 true=电流
void gm6020_group_init(gm6020_group_t *g, uint8_t group_no, bool current_mode);

// 电机初始化并绑定到组：返回 0 成功，-1 失败
int  gm6020_init(gm6020_t *m, uint8_t id, gm6020_group_t *g);

// 设电压目标（单位 V）只写不发
void gm6020_set_voltage(gm6020_t *m, float voltage);
//设电流目标（单位A）只写不发
void gm6020_set_current(gm6020_t *m, float current_a);
// 把整组 4 个槽位打包成一帧 8 字节发出去：返回 0 成功
int  gm6020_flush(gm6020_t *m);

// 反馈解析：帧 ID 等于 0x204+id 才生效 可以在上面改
int  gm6020_parse(gm6020_t *m, const can_frame_t *f);
//can接收回调电机数据
void on_can_rx(can_frame_t *f);
#endif //INC_32H723_GM6020_H
