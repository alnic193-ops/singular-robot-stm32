#ifndef __ARM_TASK_H__
#define __ARM_TASK_H__

#include <stdint.h>
#include "dm_motor.h"

/* 机械臂: DM电机位置速度模式, CAN2
 * 上位机下发角度制(度), 内部换算为弧度
 */
#define ARM_JOINT_COUNT     2
#define ARM_DEG2RAD         0.0174533f   // 度→弧度 (PI/180)
#define ARM_RAD2DEG         57.2957795f  // 弧度→度 (180/PI)

/* 角度限位(度) */
#define ARM_YAW_MIN        -91.0f   // Pitch 最小角度
#define ARM_YAW_MAX         23.0f   // Pitch 最大角度
#define ARM_ROLL_MIN      -180.0f   // Roll 最小角度
#define ARM_ROLL_MAX       180.0f   // Roll 最大角度

/* 全局变量 */
extern uint8_t g_arm_enable;
extern float   g_arm_yaw;       // Pitch p_des (度)
extern float   g_arm_roll;      // Roll  p_des (度)
extern float   g_arm_yaw_v;     // Pitch v_des (rad/s, 上位机直接下发rad/s)
extern float   g_arm_roll_v;    // Roll  v_des (rad/s, 上位机直接下发rad/s)
extern uint8_t g_arm_updated;

/* Watch窗口维护触发、故障标志与电机主结构体(全局可见) */
extern uint8_t          g_arm_set_zero;
extern uint8_t          g_arm_save_zero;
extern uint8_t          g_arm_clear_err;
extern volatile uint8_t g_arm_fault;
extern DM_Motor_t       dm_pitch;
extern DM_Motor_t       dm_roll;
extern uint8_t          dm_online[ARM_JOINT_COUNT];
extern uint8_t          dm_seen_online[ARM_JOINT_COUNT];

/* 单台达妙DM电机错误与在线状态快照(用于上行遥测打包) */
typedef struct {
    uint8_t online;          // 1:在线, 0:掉线(>1000ms无反馈帧)
    uint8_t enabled;         // ERR == 1
    uint8_t fault;           // ERR >= 2 (0x2~0x7编码器/校准故障, 0x8~0xE电气/温度/失联/过载)
    uint8_t param_synced;    // 上电读取PMAX/VMAX/TMAX/CTRL_MODE完成位图
    uint8_t error_code;      // 反馈帧原值 ERR (0x0~0xE)
    int8_t  temp_mos;        // MOS温度 (℃)
    int8_t  temp_rotor;      // 电机线圈温度 (℃)
} DM_Health_t;

/* 对外接口 */
void Arm_PreInit(void);
void Arm_Init(void);
void Arm_Control(void);
void Arm_SetAxisTarget(uint8_t axis_mask, float pitch_deg, float roll_deg, float pitch_v, float roll_v);
void Arm_EmergencyStop(uint8_t disable_motors);
void Arm_GetMotorHealth(uint8_t index, DM_Health_t *out);
void Arm_ClearFaultMask(uint8_t dm_mask);

#endif

