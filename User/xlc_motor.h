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

/* 状态字与错误诊断结构体 */
typedef struct {
    volatile uint16_t status_word;           // 6041h 状态字
    volatile uint16_t error_code;            // 603Fh 驱动器故障码(厂家自定义, 如0x0201=Er.201)
    volatile uint8_t  error_register;        // 1001h CANopen 错误寄存器
    volatile uint16_t emcy_code;             // 0x080+ID 紧急报文(EMCY)错误码
    volatile uint32_t last_err_history;      // 1003h:01 最近一次引发EMCY的故障记录
    volatile uint8_t  emcy_mfr[5];           // EMCY 厂商自定义错误字段(Bytes 3..7)
    volatile uint32_t emcy_cnt;              // EMCY 累计接收次数
    volatile uint8_t  nmt_state;             // 0x700+ID NMT状态(0x00上线/0x04停机/0x05运行/0x7F预操作/0xFF未知)
    volatile uint32_t sdo_abort_cnt;         // SDO 异常响应(0x80)次数
    volatile uint32_t last_sdo_abort;        // 最近一次 SDO Abort 码
    volatile bool ready_to_switch_on;
    volatile bool switched_on;
    volatile bool operation_enabled;
    volatile bool fault;
    volatile bool voltage_enabled;
    volatile bool quick_stop;
    volatile bool switch_on_disabled;
    volatile bool warning;
    volatile bool target_reached;
    volatile bool remote;
    volatile bool homing_attained;
    volatile bool homing_error;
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
    uint32_t EMCY_ID;             // EMCY 紧急报文 COB-ID (0x080 + Node-ID)
    uint32_t NMT_Guard_ID;        // NMT 上线/心跳 COB-ID (0x700 + Node-ID)

    volatile uint8_t  need_reinit; // 收到0x700+ID上线报文(驱动器断电重启)时置1
    volatile uint32_t bootup_cnt;  // 驱动器上线/重启计数
    volatile uint32_t rx_cnt;      // 有效CAN接收计数(用于在线/掉线超时判断)
    volatile uint32_t tpdo2_rx_cnt;// TPDO2接收计数(用于识别晚通电未配PDO的驱动器)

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
void XLC_Motor_RequestSdoRead(XLC_Motor_t *motor, uint16_t index, uint8_t subindex);
void XLC_Motor_SetMode(XLC_Motor_t *motor, int8_t mode);
void XLC_Motor_CommandWord(XLC_Motor_t *motor, uint16_t control);
void XLC_Motor_OpMode(XLC_Motor_t *motor);
void XLC_Motor_FaultReset(XLC_Motor_t *motor);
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
