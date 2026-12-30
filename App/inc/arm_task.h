#ifndef __ARM_TASK_H__
#define __ARM_TASK_H__

#include <stdint.h>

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

/* Watch窗口维护触发标志 */
extern uint8_t g_arm_set_zero;
extern uint8_t g_arm_save_zero;
extern uint8_t g_arm_clear_err;

/* 对外接口 */
void Arm_Init(void);
void Arm_Control(void);

#endif

