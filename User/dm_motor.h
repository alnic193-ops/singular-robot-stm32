#ifndef DM_MOTOR_H
#define DM_MOTOR_H

#include <stdint.h>
#include <stdbool.h>

/* DM电机结构体 */
typedef struct {
    uint32_t motor_id;              // 电机CAN ID (拨码设定)

    /* ---- 反馈(电机回报, FDCAN2中断写入) ---- */
    volatile float    feedback_pos;          // 实际位置 rad
    volatile float    feedback_vel;          // 实际速度 rad/s
    volatile float    feedback_torque;       // 实际力矩 Nm
    volatile uint8_t  error;                 // 错误码 (0失能,1使能,8超压,9欠压,A过流,B MOS过温,C线圈过温,D通讯丢失,E过载)
    volatile int8_t   temp_mos;              // MOS温度 (℃)
    volatile int8_t   temp_rotor;            // 电机线圈温度 (℃)
    volatile uint8_t  feedback_valid;        // 是否已收到过有效反馈帧

    /* ---- 硬件抽象 ---- */
    void (*can_tx_func)(uint32_t cob_id, const uint8_t *data, uint8_t dlc);
} DM_Motor_t;


/* ===== API ===== */
void DM_Motor_Init(DM_Motor_t *motor, uint32_t motor_id,
                   void (*tx_func)(uint32_t, const uint8_t*, uint8_t));

void DM_Motor_Enable(DM_Motor_t *motor);
void DM_Motor_Disable(DM_Motor_t *motor);
void DM_Motor_SetZero(DM_Motor_t *motor);    // 保存当前位置为零点(0xFE, 建议失能下执行)
void DM_Motor_ClearError(DM_Motor_t *motor); // 清除电机错误(0xFB)
void DM_Motor_SaveZero(DM_Motor_t *motor);   // 存储参数到Flash(0x7FF/0xAA, 仅失能下生效, 耗时<=30ms)

/* 位置速度模式: p_des(float32) + v_des(float32), CAN ID=0x100+motor_id */
void DM_Motor_SendPosSpeed(DM_Motor_t *motor, float p_des, float v_des);

/* 解析反馈帧, 在CAN接收回调中调用 */
void DM_Motor_ParseFeedback(DM_Motor_t *motor, uint32_t rx_id,
                            const uint8_t *rx_data);

#endif
