#ifndef XLC_MOTOR_H
#define XLC_MOTOR_H

#include <stdint.h>
#include <stdbool.h>

/* 电机工作模式常量定义 */
#define XLC_MODE_POSITION 1
#define XLC_MODE_VELOCITY 3
#define XLC_MODE_TORQUE   4
#define XLC_MODE_HOMING   6

/* SDO 读写标志 */
#define XLC_WRITE_DATA 1
#define XLC_READ_DATA  0

/* 状态字结构体 */
typedef struct {
    uint16_t status_word;
    bool ready_to_switch_on;
    bool switched_on;
    bool operation_enabled;
    bool fault;
    bool voltage_enabled;
    bool quick_stop;
    bool switch_on_disabled;
    bool warning;
    bool target_reached;
    bool remote;
    bool homing_attained;
    bool homing_error;
} XLC_Status_t;


/* 实际物理值监控结构体 */
typedef struct {
    double actual_position;  // 单位：度
    double actual_velocity;  // 单位：度/s
    double actual_torque;    // 单位：N*m
    uint8_t actual_mode;
} XLC_Actual_t;

/* 电机控制句柄结构体 (模拟面向对象) */
typedef struct XLC_Motor {
    uint32_t motor_id;
    uint32_t can_id;
    uint32_t mode;

    uint32_t SDO_Request_ID;
    uint32_t SDO_Response_ID;

    uint8_t PDO_lock;
    uint32_t TPDO0_ID;
    uint32_t TPDO1_ID;
    uint32_t TPDO2_ID;
    uint32_t TPDO3_ID;

    uint32_t RPDO1_ID;            // RPDO1 COB-ID (用于速度控制)

    XLC_Status_t status;
    XLC_Actual_t actual;


    // 硬件抽象层：底层 CAN 发送函数指针，需在初始化时绑定
    void (*can_tx_func)(uint32_t cob_id, const uint8_t *data, uint8_t dlc);
    // 硬件抽象层：毫秒级延时函数指针（如绑定 HAL_Delay）
    void (*delay_ms_func)(uint32_t ms);



} XLC_Motor_t;

/* 函数声明 */
void XLC_Motor_Init(XLC_Motor_t *motor, uint32_t motor_id, uint32_t mode,
                    void (*tx_func)(uint32_t, const uint8_t*, uint8_t),
                    void (*delay_func)(uint32_t));


void XLC_Motor_CanMsgCallback(XLC_Motor_t *motor, uint32_t rx_id, const uint8_t *rx_data, uint8_t dlc);
void XLC_Motor_SendSdoMessage(XLC_Motor_t *motor, uint16_t index, uint8_t subindex, const uint8_t *data, uint8_t size, bool is_write);
void XLC_Motor_SetMode(XLC_Motor_t *motor, int8_t mode);
void XLC_Motor_CommandWord(XLC_Motor_t *motor, uint16_t control);
void XLC_Motor_OpMode(XLC_Motor_t *motor);
void XLC_Motor_Enable(XLC_Motor_t *motor);
void XLC_Motor_Disable(XLC_Motor_t *motor);
void XLC_Motor_TPOD(XLC_Motor_t *motor);
void XLC_Motor_ConfigRPDO(XLC_Motor_t *motor, double accel, double decel);
void XLC_Motor_SendSpeedRPDO(XLC_Motor_t *motor, double velocity);

void XLC_Motor_PositionControl(XLC_Motor_t *motor, double position_angle, double velocity, double accel, double decel);
void XLC_Motor_SpeedControl(XLC_Motor_t *motor, double velocity, double accel, double decel);
void XLC_Motor_TorqueControl(XLC_Motor_t *motor, double torque);
void XLC_Motor_ZeroControl(XLC_Motor_t *motor);

/* LSS (Layer Setting Services) 节点ID配置 */
void XLC_Motor_LSS_ConfigNodeId(uint32_t current_node_id, uint32_t new_node_id,
                                void (*tx_func)(uint32_t, const uint8_t*, uint8_t),
                                void (*delay_func)(uint32_t));

#endif /* XLC_MOTOR_H */
