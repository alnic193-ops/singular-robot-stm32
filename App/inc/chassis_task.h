#ifndef __CHASSIS_TASK_H__
#define __CHASSIS_TASK_H__

#include <stdint.h>
#include "xlc_motor.h"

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

#define XLC_MOTOR_COUNT    5U   // 0..3:底盘四轮(ID 1..4), 4:水泵(ID 6)

/* 单台XLC伺服错误与在线状态快照(用于上行遥测打包) */
typedef struct {
    uint8_t  online;         // 1:在线, 0:掉线(>500ms无CAN反馈)
    uint8_t  op_enabled;     // 6041h Bit2
    uint8_t  fault;          // 6041h Bit3 或非零EMCY
    uint8_t  warning;        // 6041h Bit7 (DS2-C报警/警告位)
    uint8_t  emcy_active;    // 收到非零EMCY紧急报文
    uint8_t  sdo_abort;      // 曾发生SDO异常响应(0x80)
    uint8_t  nmt_state;      // 0x700+ID 状态字节 (0x00/0x04/0x05/0x7F/0xFF未知)
    uint8_t  error_register; // 1001h CANopen 错误寄存器
    uint16_t error_code;     // 603Fh 驱动器故障码(如0x0201=Er.201)
    uint16_t emcy_code;      // 0x080+ID EMCY 错误码
    uint16_t status_word;    // 6041h 完整状态字
} XLC_Health_t;

/* 故障状态标志与电机主结构体(全局变量, 可在Keil Watch直接查看) */
extern volatile uint8_t g_chassis_fault;
extern volatile uint8_t g_pump_fault;
extern XLC_Motor_t xlc_motor_1;
extern XLC_Motor_t xlc_motor_2;
extern XLC_Motor_t xlc_motor_3;
extern XLC_Motor_t xlc_motor_4;
extern XLC_Motor_t xlc_pump;
extern uint8_t     xlc_online[XLC_MOTOR_COUNT];
extern uint8_t     xlc_seen_online[XLC_MOTOR_COUNT];

/* 对外接口 */
void Chassis_PreInit(void);
void Chassis_Init(void);
void Chassis_Control(void);
void Chassis_EmergencyStop(void);
void Pump_PreInit(void);
void Pump_Init(void);
void Pump_Control(void);
void Pump_EmergencyStop(void);
void Chassis_GetMotorHealth(uint8_t index, XLC_Health_t *out);
void Chassis_ClearFaultMask(uint8_t xlc_mask);

#endif

