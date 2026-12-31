#ifndef DM_MOTOR_H
#define DM_MOTOR_H

#include <stdint.h>
#include <stdbool.h>

/* 达妙寄存器地址(RID, 见说明书寄存器列表) */
#define DM_RID_CTRL_MODE    0x0AU   // 控制模式 (1:MIT, 2:位置速度, 3:速度, 4:力位混控)
#define DM_RID_PMAX         0x15U   // 位置映射范围 (rad)
#define DM_RID_VMAX         0x16U   // 速度映射范围 (rad/s)
#define DM_RID_TMAX         0x17U   // 力矩映射范围 (Nm)

/* 达妙反馈帧 ERR(D[0]高4位)定义(合并 DM-J4340-2EC V1.1 & DM-J10422P-2EC 手册):
 *   0x0: 失能(正常)              0x1: 使能(正常)
 *   0x2: 电机侧编码器未识别      0x3: 输出轴编码器/校准异常
 *   0x4: 传感器输出异常          0x5: 电机编码器校准/读取错误
 *   0x7: 读取编码器错误          0x8: 超压
 *   0x9: 欠压                    0xA: 过电流
 *   0xB: MOS过温                 0xC: 电机线圈过温
 *   0xD: 通讯丢失                0xE: 过载
 */
#define DM_ERR_DISABLED     0x0U
#define DM_ERR_ENABLED      0x1U
#define DM_IS_FAULT(err)    ((err) >= 2U)

/* DM电机结构体 */
typedef struct {
    uint32_t motor_id;              // 电机CAN ID (拨码/ESC_ID设定)

    /* ---- 反馈映射范围(默认±12.5/±45/±18, 上电自动读取电机真实参数覆盖) ---- */
    volatile float    p_max;
    volatile float    v_max;
    volatile float    t_max;
    volatile uint32_t ctrl_mode;    // 读回的电机控制模式寄存器
    volatile uint8_t  param_synced; // bit0:PMAX bit1:VMAX bit2:TMAX bit3:CTRL_MODE
    volatile uint8_t  save_ack;     // 收到0xAA存Flash成功回包计数

    /* ---- 反馈(电机回报, FDCAN2中断写入) ---- */
    volatile float    feedback_pos;          // 实际位置 rad
    volatile float    feedback_vel;          // 实际速度 rad/s
    volatile float    feedback_torque;       // 实际力矩 Nm
    volatile uint8_t  error;                 // 错误码 (0失能,1使能,2~7编码器/传感器故障,8~E过压/欠压/过流/过温/失联/过载)
    volatile int8_t   temp_mos;              // MOS温度 (℃)
    volatile int8_t   temp_rotor;            // 电机线圈温度 (℃)
    volatile uint8_t  feedback_valid;        // 是否已收到过有效反馈帧
    volatile uint32_t rx_cnt;                // 有效状态反馈帧计数(用于在线/掉线超时判断)

    /* ---- 硬件抽象 ---- */
    void (*can_tx_func)(uint32_t cob_id, const uint8_t *data, uint8_t dlc);
} DM_Motor_t;


/* ===== API ===== */
void DM_Motor_Init(DM_Motor_t *motor, uint32_t motor_id,
                   void (*tx_func)(uint32_t, const uint8_t*, uint8_t));

void DM_Motor_SetRange(DM_Motor_t *motor, float p_max, float v_max, float t_max);
void DM_Motor_ReadParam(DM_Motor_t *motor, uint8_t rid); // 读取寄存器(0x7FF, 0x33)

void DM_Motor_Enable(DM_Motor_t *motor);
void DM_Motor_Disable(DM_Motor_t *motor);
void DM_Motor_SetZero(DM_Motor_t *motor);    // 保存当前位置为零点(0xFE, 建议失能下执行)
void DM_Motor_ClearError(DM_Motor_t *motor); // 清除电机错误(0xFB)
void DM_Motor_SaveZero(DM_Motor_t *motor);   // 存储参数到Flash(0x7FF/0xAA, 仅失能下生效, 耗时<=30ms)

/* 位置速度模式: p_des(float32) + v_des(float32), CAN ID=0x100+motor_id */
void DM_Motor_SendPosSpeed(DM_Motor_t *motor, float p_des, float v_des);

/* 解析反馈帧及寄存器回包(要求DLC==8), 在CAN接收回调中调用 */
void DM_Motor_ParseFeedback(DM_Motor_t *motor, uint32_t rx_id,
                            const uint8_t *rx_data);

#endif

