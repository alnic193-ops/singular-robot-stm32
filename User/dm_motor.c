#include "dm_motor.h"
#include <string.h>

/* 反馈帧参数范围 (匹配官方例程 bsp_can.h) */
#define POS_MIN    (-12.5f)    // rad
#define POS_MAX    ( 12.5f)
#define VEL_MIN    (-45.0f)    // rad/s
#define VEL_MAX    ( 45.0f)
#define TORQUE_MIN (-18.0f)    // Nm
#define TORQUE_MAX ( 18.0f)

/* ---- uint → float (反馈解码) ---- */
static float uint_to_float(int x_int, float x_min, float x_max, int bits)
{
    float span = x_max - x_min;
    float offset = x_min;
    return ((float)x_int) * span / ((float)((1 << bits) - 1)) + offset;
}


void DM_Motor_Init(DM_Motor_t *motor, uint32_t motor_id,
                   void (*tx_func)(uint32_t, const uint8_t*, uint8_t))
{
    memset(motor, 0, sizeof(DM_Motor_t));
    motor->motor_id = motor_id;
    motor->can_tx_func = tx_func;
}

/* ---- 特殊命令: CAN ID = 0x100 + motor_id ---- */
static void DM_Motor_SendSpecial(DM_Motor_t *motor, uint8_t last_byte)
{
    if (motor->can_tx_func == NULL) return;
    uint8_t buf[8];
    memset(buf, 0xFF, 8);
    buf[7] = last_byte;
    motor->can_tx_func(0x100 + motor->motor_id, buf, 8);
}

void DM_Motor_Enable(DM_Motor_t *motor)
{
    DM_Motor_SendSpecial(motor, 0xFC);
}

void DM_Motor_Disable(DM_Motor_t *motor)
{
    DM_Motor_SendSpecial(motor, 0xFD);
}

void DM_Motor_SetZero(DM_Motor_t *motor)
{
    DM_Motor_SendSpecial(motor, 0xFE);
}

void DM_Motor_SaveZero(DM_Motor_t *motor)
{
    DM_Motor_SendSpecial(motor, 0xFB);
}

/* ---- 位置速度控制(官方例程 PosSpeed_CtrlMotor) ---- */
void DM_Motor_SendPosSpeed(DM_Motor_t *motor, float p_des, float v_des)
{
    if (motor->can_tx_func == NULL) return;

    /* 帧格式: p_des(float32 LE) + v_des(float32 LE), 共8字节 */
    uint8_t *pbuf = (uint8_t *)&p_des;
    uint8_t *vbuf = (uint8_t *)&v_des;

    uint8_t buf[8];
    buf[0] = pbuf[0];
    buf[1] = pbuf[1];
    buf[2] = pbuf[2];
    buf[3] = pbuf[3];
    buf[4] = vbuf[0];
    buf[5] = vbuf[1];
    buf[6] = vbuf[2];
    buf[7] = vbuf[3];

    motor->can_tx_func(0x100 + motor->motor_id, buf, 8);
}

/* ---- 反馈解析(官方例程格式) ---- */
void DM_Motor_ParseFeedback(DM_Motor_t *motor, uint32_t rx_id,
                            const uint8_t *rx_data)
{
    if (motor == NULL || rx_data == NULL) return;

    /* 反馈帧 CAN ID = motor_id */
    if (rx_id != motor->motor_id) return;

    uint16_t pos_raw = ((uint16_t)rx_data[1] << 8) | rx_data[2];
    motor->feedback_pos = uint_to_float((int)pos_raw, POS_MIN, POS_MAX, 16);

    uint16_t vel_raw = ((uint16_t)rx_data[3] << 4) | (rx_data[4] >> 4);
    motor->feedback_vel = uint_to_float((int)vel_raw, VEL_MIN, VEL_MAX, 12);

    uint16_t t_raw = ((uint16_t)(rx_data[4] & 0x0F) << 8) | rx_data[5];
    motor->feedback_torque = uint_to_float((int)t_raw, TORQUE_MIN, TORQUE_MAX, 12);
}
