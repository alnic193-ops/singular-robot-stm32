#include "chassis_task.h"
#include "fdcan.h"
#include "can_bsp.h"
#include "xlc_motor.h"
#include "cmsis_os.h"

/* === 全局变量 === */
uint8_t g_chassis_enable = 0;
double  g_cmd_vx = 0.0;
double  g_cmd_vy = 0.0;
double  g_cmd_wz = 0.0;
uint8_t g_speed_updated = 0;

uint8_t g_pump_enable = 0;
float   g_pump_speed  = 0.0f;
uint8_t g_pump_updated = 0;

/* XLC电机实例 */
static XLC_Motor_t xlc_motor_1;
static XLC_Motor_t xlc_motor_2;
static XLC_Motor_t xlc_motor_3;
static XLC_Motor_t xlc_motor_4;
static XLC_Motor_t xlc_pump;

/* 底盘轮速 */
static double motor_1_speed = 0;
static double motor_2_speed = 0;
static double motor_3_speed = 0;
static double motor_4_speed = 0;

/* 底盘使能边沿检测 */
static uint8_t chassis_able_prev = 0;
static uint8_t pump_was_enabled = 0;


/* ===== CAN发送函数(FDCAN1) ===== */
static void CAN_TX_1(uint32_t cob_id, const uint8_t *data, uint8_t dlc)
{ fdcanx_send_data(&hfdcan1, cob_id, (uint8_t *)data, dlc); }

static void CAN_TX_2(uint32_t cob_id, const uint8_t *data, uint8_t dlc)
{ fdcanx_send_data(&hfdcan1, cob_id, (uint8_t *)data, dlc); }

static void CAN_TX_3(uint32_t cob_id, const uint8_t *data, uint8_t dlc)
{ fdcanx_send_data(&hfdcan1, cob_id, (uint8_t *)data, dlc); }

static void CAN_TX_4(uint32_t cob_id, const uint8_t *data, uint8_t dlc)
{ fdcanx_send_data(&hfdcan1, cob_id, (uint8_t *)data, dlc); }

static void CAN_TX_PUMP(uint32_t cob_id, const uint8_t *data, uint8_t dlc)
{ fdcanx_send_data(&hfdcan1, cob_id, (uint8_t *)data, dlc); }

static void OS_Delay(uint32_t ms) { osDelay(ms); }


/* ===== 底盘运动学 ===== */
static void Move_Transfrom(double Vx, double Vy, double Vz)
{
    /*
		motor_1_speed =   Vx+Vy-Vz*(0.75/2+0.75/2);
    motor_2_speed =   Vx-Vy-Vz*(0.75/2+0.75/2);
    motor_3_speed = -(Vx+Vy+Vz*(0.75/2+0.75/2));
    motor_4_speed = -(Vx-Vy+Vz*(0.75/2+0.75/2));

	*/
	  motor_1_speed =   Vx-Vy-Vz*(0.75/2+0.75/2);
    motor_2_speed =   Vx+Vy-Vz*(0.75/2+0.75/2);
    motor_3_speed = -(Vx-Vy+Vz*(0.75/2+0.75/2));
    motor_4_speed = -(Vx+Vy+Vz*(0.75/2+0.75/2));

	
	
    static double motor_radius = 0.152;  // 轮子半径152mm
    motor_1_speed /= motor_radius;
    motor_2_speed /= motor_radius;
    motor_3_speed /= motor_radius;
    motor_4_speed /= motor_radius;

    static double gear_ratio = 5.0;  // 减速比1:5
    motor_1_speed = (motor_1_speed * gear_ratio * 180)/3.14159;
    motor_2_speed = (motor_2_speed * gear_ratio * 180)/3.14159;
    motor_3_speed = (motor_3_speed * gear_ratio * 180)/3.14159;
    motor_4_speed = (motor_4_speed * gear_ratio * 180)/3.14159;
}


/* ===== 初始化 ===== */
void Chassis_Init(void)
{
    double accel = 7500.0;
    double decel = 7500.0;

    XLC_Motor_Init(&xlc_motor_1, 1, XLC_MODE_VELOCITY, CAN_TX_1, OS_Delay);
    osDelay(5); XLC_Motor_OpMode(&xlc_motor_1); osDelay(5);
    XLC_Motor_SetMode(&xlc_motor_1, XLC_MODE_VELOCITY); osDelay(5);
    XLC_Motor_ConfigRPDO(&xlc_motor_1, accel, decel); osDelay(5);

    XLC_Motor_Init(&xlc_motor_2, 2, XLC_MODE_VELOCITY, CAN_TX_2, OS_Delay);
    osDelay(5); XLC_Motor_OpMode(&xlc_motor_2); osDelay(5);
    XLC_Motor_SetMode(&xlc_motor_2, XLC_MODE_VELOCITY); osDelay(5);
    XLC_Motor_ConfigRPDO(&xlc_motor_2, accel, decel); osDelay(5);

    XLC_Motor_Init(&xlc_motor_3, 3, XLC_MODE_VELOCITY, CAN_TX_3, OS_Delay);
    osDelay(5); XLC_Motor_OpMode(&xlc_motor_3); osDelay(5);
    XLC_Motor_SetMode(&xlc_motor_3, XLC_MODE_VELOCITY); osDelay(5);
    XLC_Motor_ConfigRPDO(&xlc_motor_3, accel, decel); osDelay(5);

    XLC_Motor_Init(&xlc_motor_4, 4, XLC_MODE_VELOCITY, CAN_TX_4, OS_Delay);
    osDelay(5); XLC_Motor_OpMode(&xlc_motor_4); osDelay(5);
    XLC_Motor_SetMode(&xlc_motor_4, XLC_MODE_VELOCITY); osDelay(5);
    XLC_Motor_ConfigRPDO(&xlc_motor_4, accel, decel); osDelay(5);
}

void Pump_Init(void)
{
    double accel = 5000.0;
    double decel = 5000.0;

    XLC_Motor_Init(&xlc_pump, 6, XLC_MODE_VELOCITY, CAN_TX_PUMP, OS_Delay);
    osDelay(5); XLC_Motor_OpMode(&xlc_pump); osDelay(5);
    XLC_Motor_SetMode(&xlc_pump, XLC_MODE_VELOCITY); osDelay(5);
    XLC_Motor_ConfigRPDO(&xlc_pump, accel, decel); osDelay(5);
}


/* ===== 每周期调用 ===== */
void Chassis_Control(void)
{
    if (g_chassis_enable)
    {
        if (!chassis_able_prev)
        {
            XLC_Motor_Enable(&xlc_motor_1);
            XLC_Motor_Enable(&xlc_motor_2);
            XLC_Motor_Enable(&xlc_motor_3);
            XLC_Motor_Enable(&xlc_motor_4);
        }

        Move_Transfrom(g_cmd_vx, g_cmd_vy, g_cmd_wz);
        XLC_Motor_SendSpeedRPDO(&xlc_motor_1, motor_1_speed);
        XLC_Motor_SendSpeedRPDO(&xlc_motor_2, motor_2_speed);
        XLC_Motor_SendSpeedRPDO(&xlc_motor_3, motor_3_speed);
        XLC_Motor_SendSpeedRPDO(&xlc_motor_4, motor_4_speed);
    }
    else
    {
        /* 下降沿仅执行一次停车与失能, 避免每2ms向FDCAN1洪泛SDO/RPDO */
        if (chassis_able_prev)
        {
            XLC_Motor_SendSpeedRPDO(&xlc_motor_1, 0.0);
            XLC_Motor_SendSpeedRPDO(&xlc_motor_2, 0.0);
            XLC_Motor_SendSpeedRPDO(&xlc_motor_3, 0.0);
            XLC_Motor_SendSpeedRPDO(&xlc_motor_4, 0.0);

            XLC_Motor_Disable(&xlc_motor_1);
            XLC_Motor_Disable(&xlc_motor_2);
            XLC_Motor_Disable(&xlc_motor_3);
            XLC_Motor_Disable(&xlc_motor_4);
        }
    }
    chassis_able_prev = g_chassis_enable;
}

void Pump_Control(void)
{
    if (g_pump_enable)
    {
        if (!pump_was_enabled)
        {
            XLC_Motor_Enable(&xlc_pump);
        }
        XLC_Motor_SendSpeedRPDO(&xlc_pump, (double)g_pump_speed);
    }
    else
    {
        if (pump_was_enabled)
        {
            XLC_Motor_SendSpeedRPDO(&xlc_pump, 0.0);
            XLC_Motor_Disable(&xlc_pump);
        }
    }
    pump_was_enabled = g_pump_enable;
}

/* FDCAN1接收回调(覆盖 can_bsp.c 中的weak定义): 分发新力川伺服反馈 */
void fdcan1_rx_callback(void)
{
    uint32_t rx_id = 0;
    uint8_t buf[8];
    uint8_t len = fdcanx_receive(&hfdcan1, &rx_id, buf);
    if (len == 0U) return;

    XLC_Motor_CanMsgCallback(&xlc_motor_1, rx_id, buf, len);
    XLC_Motor_CanMsgCallback(&xlc_motor_2, rx_id, buf, len);
    XLC_Motor_CanMsgCallback(&xlc_motor_3, rx_id, buf, len);
    XLC_Motor_CanMsgCallback(&xlc_motor_4, rx_id, buf, len);
    XLC_Motor_CanMsgCallback(&xlc_pump,    rx_id, buf, len);
}
