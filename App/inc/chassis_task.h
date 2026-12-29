#ifndef __CHASSIS_TASK_H__
#define __CHASSIS_TASK_H__

#include <stdint.h>

/* 底盘全局变量 */
extern uint8_t g_chassis_enable;
extern double  g_cmd_vx;
extern double  g_cmd_vy;
extern double  g_cmd_wz;
extern uint8_t g_speed_updated;

/* 泵全局变量 */
extern uint8_t g_pump_enable;
extern float   g_pump_speed;
extern uint8_t g_pump_updated;

/* 对外接口 */
void Chassis_Init(void);
void Chassis_Control(void);
void Pump_Init(void);
void Pump_Control(void);

#endif
