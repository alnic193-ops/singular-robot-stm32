#include "dm_motor.h"
#include <string.h>
#include <math.h>

/* 默认反馈帧参数范围(上电读回电机真实PMAX/VMAX/TMAX后自动覆盖) */
#define DM_DEFAULT_PMAX    (12.5f)    // rad
#define DM_DEFAULT_VMAX    (45.0f)    // rad/s
#define DM_DEFAULT_TMAX    (18.0f)    // Nm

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
    motor->p_max       = DM_DEFAULT_PMAX;
    motor->v_max       = DM_DEFAULT_VMAX;
    motor->t_max       = DM_DEFAULT_TMAX;
    motor->can_tx_func = tx_func;
    motor->motor_id    = motor_id;
}

void DM_Motor_SetRange(DM_Motor_t *motor, float p_max, float v_max, float t_max)
{
    if (motor == NULL) return;
    if (isfinite(p_max) && p_max > 0.0f) motor->p_max = p_max;
    if (isfinite(v_max) && v_max > 0.0f) motor->v_max = v_max;
    if (isfinite(t_max) && t_max > 0.0f) motor->t_max = t_max;
}

/* ---- 读取寄存器(达妙说明书: ID=0x7FF, DLC=4, CANID_L CANID_H 0x33 RID) ---- */
void DM_Motor_ReadParam(DM_Motor_t *motor, uint8_t rid)
{
    if (motor == NULL || motor->can_tx_func == NULL || motor->motor_id == 0U) return;
    uint8_t buf[4];
    buf[0] = (uint8_t)(motor->motor_id & 0xFFU);
    buf[1] = (uint8_t)((motor->motor_id >> 8) & 0xFFU);
    buf[2] = 0x33U;
    buf[3] = rid;
    motor->can_tx_func(0x7FFU, buf, 4U);
}

/* ---- 特殊命令: CAN ID = 0x100 + motor_id ---- */
static void DM_Motor_SendSpecial(DM_Motor_t *motor, uint8_t last_byte)
{
    if (motor == NULL || motor->can_tx_func == NULL) return;
    uint8_t buf[8];
    memset(buf, 0xFF, 8);
    buf[7] = last_byte;
    motor->can_tx_func(0x100U + motor->motor_id, buf, 8U);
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

void DM_Motor_ClearError(DM_Motor_t *motor)
{
    DM_Motor_SendSpecial(motor, 0xFB);
}

/* ---- 存储参数到片内Flash(达妙说明书: ID=0x7FF, DLC=4, CANID_L CANID_H 0xAA 0x01) ---- */
void DM_Motor_SaveZero(DM_Motor_t *motor)
{
    if (motor == NULL || motor->can_tx_func == NULL) return;
    uint8_t buf[4];
    buf[0] = (uint8_t)(motor->motor_id & 0xFFU);
    buf[1] = (uint8_t)((motor->motor_id >> 8) & 0xFFU);
    buf[2] = 0xAAU;
    buf[3] = 0x01U;
    motor->can_tx_func(0x7FFU, buf, 4U);
}

/* ---- 位置速度控制(官方例程 PosSpeed_CtrlMotor) ---- */
void DM_Motor_SendPosSpeed(DM_Motor_t *motor, float p_des, float v_des)
{
    if (motor == NULL || motor->can_tx_func == NULL) return;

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

    motor->can_tx_func(0x100U + motor->motor_id, buf, 8U);
}

/* ---- 反馈解析(区分寄存器/存Flash回包与常规状态反馈, 兼容MST_ID==motor_id及MST_ID==0) ---- */
void DM_Motor_ParseFeedback(DM_Motor_t *motor, uint32_t rx_id,
                            const uint8_t *rx_data)
{
    if (motor == NULL || rx_data == NULL || motor->motor_id == 0U) return;

    uint8_t id_l = (uint8_t)(motor->motor_id & 0xFFU);
    uint8_t id_h = (uint8_t)((motor->motor_id >> 8) & 0xFFU);

    /* 1. 识别参数读写/存Flash响应帧 (MST_ID, D[0]=CANID_L, D[1]=CANID_H, D[2]=0x33/0x55/0xAA) */
    if ((rx_id == motor->motor_id || rx_id == 0U) &&
        rx_data[0] == id_l && rx_data[1] == id_h)
    {
        if (rx_data[2] == 0xAAU && rx_data[3] == 0x01U)
        {
            motor->save_ack++;
            return;
        }
        if (rx_data[2] == 0x33U)
        {
            uint8_t rid = rx_data[3];
            if (rid == DM_RID_PMAX || rid == DM_RID_VMAX || rid == DM_RID_TMAX)
            {
                float fval = 0.0f;
                memcpy(&fval, &rx_data[4], 4U);
                if (isfinite(fval) && fval > 0.0f && fval <= 2000.0f)
                {
                    if (rid == DM_RID_PMAX)      { motor->p_max = fval; motor->param_synced |= 0x01U; }
                    else if (rid == DM_RID_VMAX) { motor->v_max = fval; motor->param_synced |= 0x02U; }
                    else                         { motor->t_max = fval; motor->param_synced |= 0x04U; }
                }
                return;
            }
            else if (rid == DM_RID_CTRL_MODE)
            {
                uint32_t uval = 0U;
                memcpy(&uval, &rx_data[4], 4U);
                motor->ctrl_mode = uval;
                motor->param_synced |= 0x08U;
                return;
            }
        }
        if (rx_data[2] == 0x55U)
        {
            return;
        }
    }

    /* 2. 常规电机状态反馈帧 */
    uint8_t id_low4 = (uint8_t)(rx_data[0] & 0x0FU);
    if (rx_id != motor->motor_id && !(rx_id == 0U && id_low4 == (uint8_t)(motor->motor_id & 0x0FU)))
    {
        return;
    }

    motor->error = (uint8_t)((rx_data[0] >> 4) & 0x0FU);

    uint16_t pos_raw = ((uint16_t)rx_data[1] << 8) | rx_data[2];
    motor->feedback_pos = uint_to_float((int)pos_raw, -motor->p_max, motor->p_max, 16);

    uint16_t vel_raw = ((uint16_t)rx_data[3] << 4) | (rx_data[4] >> 4);
    motor->feedback_vel = uint_to_float((int)vel_raw, -motor->v_max, motor->v_max, 12);

    uint16_t t_raw = ((uint16_t)(rx_data[4] & 0x0F) << 8) | rx_data[5];
    motor->feedback_torque = uint_to_float((int)t_raw, -motor->t_max, motor->t_max, 12);

    motor->temp_mos       = (int8_t)rx_data[6];
    motor->temp_rotor     = (int8_t)rx_data[7];
    motor->feedback_valid = 1U;
    motor->rx_cnt++;
}


