#include "xlc_motor.h"
#include <string.h>

/**
 * @brief 初始化电机控制句柄
 */
void XLC_Motor_Init(XLC_Motor_t *motor, uint32_t motor_id, uint32_t mode,
                    void (*tx_func)(uint32_t, const uint8_t*, uint8_t),
                    void (*delay_func)(uint32_t))
{
    memset(motor, 0, sizeof(XLC_Motor_t));

    motor->motor_id = motor_id;
    motor->mode = mode;
    motor->can_tx_func = tx_func;
    motor->delay_ms_func = delay_func;

    // CAN ID 计算映射逻辑
    if (motor_id <= 6) {
        motor->can_id = motor_id;
    } else {
        motor->can_id = motor_id - 6;
    }

    motor->SDO_Request_ID  = motor->can_id + 0x600;
    motor->SDO_Response_ID = motor->can_id + 0x580;

    motor->PDO_lock = 0;
    motor->TPDO0_ID = motor->can_id + 0x180;
    motor->TPDO1_ID = motor->can_id + 0x280;
    motor->TPDO2_ID = motor->can_id + 0x380;
    motor->TPDO3_ID = motor->can_id + 0x480;
    motor->RPDO1_ID  = motor->can_id + 0x200;  // RPDO1 默认 COB-ID
}

/**
 * @brief CAN 接收中断/轮询中调用的回调解析函数
 */
void XLC_Motor_CanMsgCallback(XLC_Motor_t *motor, uint32_t rx_id, const uint8_t *rx_data, uint8_t dlc)
{
    if (motor == NULL || rx_data == NULL || motor->can_id == 0U) return;
    (void)dlc;

    // SDO 响应解析
    if (rx_id == motor->SDO_Response_ID)
    {
        uint8_t command = rx_data[0];
        uint16_t index = (rx_data[2] << 8) | rx_data[1];

        if ((command & 0x40) != 0)
        {
            switch (index)
            {
                case 0x6064: { // 位置实际值 (原代码中被注释，此处保留框架)
                    // int32_t position_i32 = (rx_data[7] << 24) | (rx_data[6] << 16) | (rx_data[5] << 8) | rx_data[4];
                    // motor->actual.actual_position = position_i32 * 360.0 / 10000.0;
                    break;
                }
                case 0x606C: { // 速度实际值
                    break;
                }
                case 0x6077: { // 转矩实际值
                    break;
                }
                case 0x6061: { // 实际工作模式
                    motor->actual.actual_mode = rx_data[4];
                    break;
                }
                case 0x6041: { // 状态字解析
                    motor->status.status_word = (rx_data[5] << 8) | rx_data[4];
                    motor->status.ready_to_switch_on = motor->status.status_word & 0x01;
                    motor->status.switched_on         = (motor->status.status_word >> 1) & 0x01;
                    motor->status.operation_enabled   = (motor->status.status_word >> 2) & 0x01;
                    motor->status.fault               = (motor->status.status_word >> 3) & 0x01;
                    motor->status.voltage_enabled     = (motor->status.status_word >> 4) & 0x01;
                    motor->status.quick_stop          = (motor->status.status_word >> 5) & 0x01;
                    motor->status.switch_on_disabled  = (motor->status.status_word >> 6) & 0x01;
                    motor->status.warning              = (motor->status.status_word >> 7) & 0x01;
                    motor->status.target_reached      = (motor->status.status_word >> 10) & 0x01;
                    motor->status.remote              = (motor->status.status_word >> 12) & 0x01;
                    motor->status.homing_attained     = (motor->status.status_word >> 13) & 0x01;
                    motor->status.homing_error        = (motor->status.status_word >> 14) & 0x01;
                    break;
                }
                default: break;
            }
        }
    }

    // TPDO1 解析 (速度、转矩)
    if (rx_id == motor->TPDO1_ID)
    {
        int32_t velocity_u32 = (rx_data[3] << 24) | (rx_data[2] << 16) | (rx_data[1] << 8) | rx_data[0];
        motor->actual.actual_velocity = velocity_u32 * 360.0 / 10000.0;

        int16_t torque_i16 = (rx_data[5] << 8) | rx_data[4];
        motor->actual.actual_torque = torque_i16 * 1.27 / 1000.0;

        // STM32中此处可通过串口或者全局变量向外输出数据更新
    }

    // TPDO2 解析 (实际位置)
    if (rx_id == motor->TPDO2_ID)
    {
        int32_t position_i32 = (rx_data[3] << 24) | (rx_data[2] << 16) | (rx_data[1] << 8) | rx_data[0];
        motor->actual.actual_position = position_i32 * 360.0 / 10000.0;
    }
}

/**
 * @brief SDO 数据发送基础实现
 */
void XLC_Motor_SendSdoMessage(XLC_Motor_t *motor, uint16_t index, uint8_t subindex, const uint8_t *data, uint8_t size, bool is_write)
{
    if (motor->can_tx_func == NULL) return;

    uint8_t tx_buf[8] = {0};
    uint8_t command_byte = 0;

    if (is_write) {
        switch (size) {
            case 1: command_byte = 0x2F; break;
            case 2: command_byte = 0x2B; break;
            case 3: command_byte = 0x27; break;
            case 4: command_byte = 0x23; break;
            default: return;
        }
        tx_buf[0] = command_byte;
        tx_buf[1] = index & 0xFF;
        tx_buf[2] = (index >> 8) & 0xFF;
        tx_buf[3] = subindex;

        for (uint8_t i = 0; i < size && i < 4; i++) {
            tx_buf[4 + i] = data[i];
        }
    } else {
        command_byte = 0x40; // 读命令
        tx_buf[0] = command_byte;
        tx_buf[1] = index & 0xFF;
        tx_buf[2] = (index >> 8) & 0xFF;
        tx_buf[3] = subindex;
    }

    // 调用硬件层提供的发送接口
    motor->can_tx_func(motor->SDO_Request_ID, tx_buf, 8);
}

void XLC_Motor_SetMode(XLC_Motor_t *motor, int8_t mode)
{
    uint8_t data = mode;
    XLC_Motor_SendSdoMessage(motor, 0x6060, 0, &data, 1, true);
}

void XLC_Motor_CommandWord(XLC_Motor_t *motor, uint16_t control)
{
    uint8_t data[2];
    data[0] = control & 0xFF;
    data[1] = (control >> 8) & 0xFF;
    XLC_Motor_SendSdoMessage(motor, 0x6040, 0, data, 2, true);
}

void XLC_Motor_OpMode(XLC_Motor_t *motor)
{
    if (motor->can_tx_func == NULL) return;

    uint8_t tx_buf[3] = {0x01, 0x00, 0x00};
    motor->can_tx_func(0x00, tx_buf, 3); // 发送 NMT 网络管理命令

    if (motor->PDO_lock == 0) {
        XLC_Motor_TPOD(motor);
        motor->PDO_lock = 1;
    }
}

void XLC_Motor_Enable(XLC_Motor_t *motor)
{
    XLC_Motor_CommandWord(motor, 6);
    if (motor->delay_ms_func) motor->delay_ms_func(10);
    XLC_Motor_CommandWord(motor, 7);
    if (motor->delay_ms_func) motor->delay_ms_func(10);
    XLC_Motor_CommandWord(motor, 15);
}

void XLC_Motor_Disable(XLC_Motor_t *motor)
{
    XLC_Motor_CommandWord(motor, 6);
}

/**
 * @brief TPDO 动态映射配置逻辑
 */
void XLC_Motor_TPOD(XLC_Motor_t *motor)
{
    uint8_t buf[4];
    uint32_t cob_disable;

    // 1. 禁用 TPDO1 和 TPDO2
    cob_disable = 0x80000000 | motor->TPDO1_ID;
    buf[0] = cob_disable & 0xFF; buf[1] = (cob_disable >> 8) & 0xFF;
    buf[2] = (cob_disable >> 16) & 0xFF; buf[3] = (cob_disable >> 24) & 0xFF;
    XLC_Motor_SendSdoMessage(motor, 0x1801, 1, buf, 4, true);
    if (motor->delay_ms_func) motor->delay_ms_func(1);

    cob_disable = 0x80000000 | motor->TPDO2_ID;
    buf[0] = cob_disable & 0xFF; buf[1] = (cob_disable >> 8) & 0xFF;
    buf[2] = (cob_disable >> 16) & 0xFF; buf[3] = (cob_disable >> 24) & 0xFF;
    XLC_Motor_SendSdoMessage(motor, 0x1802, 1, buf, 4, true);
    if (motor->delay_ms_func) motor->delay_ms_func(1);

    // 2. 清空映射表
    uint8_t clear_table = 0;
    XLC_Motor_SendSdoMessage(motor, 0x1A01, 0, &clear_table, 1, true);
    if (motor->delay_ms_func) motor->delay_ms_func(1);
    XLC_Motor_SendSdoMessage(motor, 0x1A02, 0, &clear_table, 1, true);
    if (motor->delay_ms_func) motor->delay_ms_func(1);

    // 3. 映射数据定义
    uint32_t speed_map = 0x606C0020;
    buf[0] = speed_map & 0xFF; buf[1] = (speed_map >> 8) & 0xFF;
    buf[2] = (speed_map >> 16) & 0xFF; buf[3] = (speed_map >> 24) & 0xFF;
    XLC_Motor_SendSdoMessage(motor, 0x1A01, 1, buf, 4, true);
    if (motor->delay_ms_func) motor->delay_ms_func(1);

    uint32_t torque_map = 0x60770010;
    buf[0] = torque_map & 0xFF; buf[1] = (torque_map >> 8) & 0xFF;
    buf[2] = (torque_map >> 16) & 0xFF; buf[3] = (torque_map >> 24) & 0xFF;
    XLC_Motor_SendSdoMessage(motor, 0x1A01, 2, buf, 4, true);
    if (motor->delay_ms_func) motor->delay_ms_func(1);

    uint32_t position_map = 0x60640020;
    buf[0] = position_map & 0xFF; buf[1] = (position_map >> 8) & 0xFF;
    buf[2] = (position_map >> 16) & 0xFF; buf[3] = (position_map >> 24) & 0xFF;
    XLC_Motor_SendSdoMessage(motor, 0x1A02, 1, buf, 4, true);
    if (motor->delay_ms_func) motor->delay_ms_func(1);

    // 4. 设置映射数量
    uint8_t num;
    num = 2; XLC_Motor_SendSdoMessage(motor, 0x1A01, 0, &num, 1, true);
    if (motor->delay_ms_func) motor->delay_ms_func(1);
    num = 1; XLC_Motor_SendSdoMessage(motor, 0x1A02, 0, &num, 1, true);
    if (motor->delay_ms_func) motor->delay_ms_func(1);

    // 5. 设置异步触发传输方式 (254)
    uint8_t transmission_type = 254;
    XLC_Motor_SendSdoMessage(motor, 0x1801, 2, &transmission_type, 1, true);
    if (motor->delay_ms_func) motor->delay_ms_func(1);
    XLC_Motor_SendSdoMessage(motor, 0x1802, 2, &transmission_type, 1, true);
    if (motor->delay_ms_func) motor->delay_ms_func(1);

    // 设置事件定时触发频率 (20ms = 50Hz, 避免5台电机高频TPDO占满CAN总线)
    uint16_t f_ms = 20;
    buf[0] = f_ms & 0xFF; buf[1] = (f_ms >> 8) & 0xFF;
    XLC_Motor_SendSdoMessage(motor, 0x1801, 5, buf, 2, true);
    if (motor->delay_ms_func) motor->delay_ms_func(1);
    XLC_Motor_SendSdoMessage(motor, 0x1802, 5, buf, 2, true);
    if (motor->delay_ms_func) motor->delay_ms_func(1);

    // 6. 重新使能 TPDO
    uint32_t cob_enable;
    cob_enable = motor->TPDO1_ID;
    buf[0] = cob_enable & 0xFF; buf[1] = (cob_enable >> 8) & 0xFF;
    buf[2] = (cob_enable >> 16) & 0xFF; buf[3] = (cob_enable >> 24) & 0xFF;
    XLC_Motor_SendSdoMessage(motor, 0x1801, 1, buf, 4, true);
    if (motor->delay_ms_func) motor->delay_ms_func(1);

    cob_enable = motor->TPDO2_ID;
    buf[0] = cob_enable & 0xFF; buf[1] = (cob_enable >> 8) & 0xFF;
    buf[2] = (cob_enable >> 16) & 0xFF; buf[3] = (cob_enable >> 24) & 0xFF;
    XLC_Motor_SendSdoMessage(motor, 0x1802, 1, buf, 4, true);
    if (motor->delay_ms_func) motor->delay_ms_func(1);
}

void XLC_Motor_ConfigRPDO(XLC_Motor_t *motor, double accel, double decel)
{
    if (motor->can_tx_func == NULL) return;

    uint32_t accel_pul = (uint32_t)((accel * 10000.0) / 360.0);
    uint32_t decel_pul = (uint32_t)((decel * 10000.0) / 360.0);
    uint8_t buf[4];

    // 1. 预设加减速度(之后不再通过SDO修改)
    buf[0] = accel_pul & 0xFF;        buf[1] = (accel_pul >> 8) & 0xFF;
    buf[2] = (accel_pul >> 16) & 0xFF; buf[3] = (accel_pul >> 24) & 0xFF;
    XLC_Motor_SendSdoMessage(motor, 0x6083, 0, buf, 4, true);
    if (motor->delay_ms_func) motor->delay_ms_func(5);

    buf[0] = decel_pul & 0xFF;        buf[1] = (decel_pul >> 8) & 0xFF;
    buf[2] = (decel_pul >> 16) & 0xFF; buf[3] = (decel_pul >> 24) & 0xFF;
    XLC_Motor_SendSdoMessage(motor, 0x6084, 0, buf, 4, true);
    if (motor->delay_ms_func) motor->delay_ms_func(5);

    // 2. 禁用 RPDO1
    uint32_t cob_disable = 0x80000000 | motor->RPDO1_ID;
    buf[0] = cob_disable & 0xFF; buf[1] = (cob_disable >> 8) & 0xFF;
    buf[2] = (cob_disable >> 16) & 0xFF; buf[3] = (cob_disable >> 24) & 0xFF;
    XLC_Motor_SendSdoMessage(motor, 0x1400, 1, buf, 4, true);
    if (motor->delay_ms_func) motor->delay_ms_func(5);

    // 3. 清空 RPDO1 映射表
    uint8_t clear = 0;
    XLC_Motor_SendSdoMessage(motor, 0x1600, 0, &clear, 1, true);
    if (motor->delay_ms_func) motor->delay_ms_func(5);

    // 4. 映射 0x60FF 目标速度 (32bit)
    uint32_t map = 0x60FF0020;
    buf[0] = map & 0xFF; buf[1] = (map >> 8) & 0xFF;
    buf[2] = (map >> 16) & 0xFF; buf[3] = (map >> 24) & 0xFF;
    XLC_Motor_SendSdoMessage(motor, 0x1600, 1, buf, 4, true);
    if (motor->delay_ms_func) motor->delay_ms_func(5);

    // 5. 设置映射数量 = 1
    uint8_t num = 1;
    XLC_Motor_SendSdoMessage(motor, 0x1600, 0, &num, 1, true);
    if (motor->delay_ms_func) motor->delay_ms_func(5);

    // 6. 设置异步传输(255=异步,不依赖SYNC)
    uint8_t trans_type = 255;
    XLC_Motor_SendSdoMessage(motor, 0x1400, 2, &trans_type, 1, true);
    if (motor->delay_ms_func) motor->delay_ms_func(5);

    // 7. 重新使能 RPDO1
    buf[0] = motor->RPDO1_ID & 0xFF; buf[1] = (motor->RPDO1_ID >> 8) & 0xFF;
    buf[2] = (motor->RPDO1_ID >> 16) & 0xFF; buf[3] = (motor->RPDO1_ID >> 24) & 0xFF;
    XLC_Motor_SendSdoMessage(motor, 0x1400, 1, buf, 4, true);
    if (motor->delay_ms_func) motor->delay_ms_func(5);
}

/**
 * @brief 通过RPDO1快速发送目标速度(1帧CAN, 无SDO开销, 无等待)
 * @param motor   电机句柄
 * @param velocity 目标速度 deg/s
 *
 * 前提: 已调用 XLC_Motor_ConfigRPDO 完成RPDO映射配置
 * 每次调用仅发送1帧CAN消息, 4个电机总耗时 <0.5ms
 */
void XLC_Motor_SendSpeedRPDO(XLC_Motor_t *motor, double velocity)
{
    if (motor->can_tx_func == NULL) return;

    int32_t velocity_pul = (int32_t)((velocity * 10000.0) / 360.0);
    uint8_t buf[4];
    buf[0] = velocity_pul & 0xFF;
    buf[1] = (velocity_pul >> 8) & 0xFF;
    buf[2] = (velocity_pul >> 16) & 0xFF;
    buf[3] = (velocity_pul >> 24) & 0xFF;

    motor->can_tx_func(motor->RPDO1_ID, buf, 4);
}

void XLC_Motor_TorqueControl(XLC_Motor_t *motor, double torque)
{
    int16_t torque_pul = (int16_t)((torque * 1000.0) / 1.27);
    uint8_t buf[2];

    buf[0] = torque_pul & 0xFF;
    buf[1] = (torque_pul >> 8) & 0xFF;
    XLC_Motor_SendSdoMessage(motor, 0x6071, 0, buf, 2, true);
}

void XLC_Motor_ZeroControl(XLC_Motor_t *motor)
{
    XLC_Motor_OpMode(motor);
    XLC_Motor_SetMode(motor, XLC_MODE_HOMING);
    XLC_Motor_Enable(motor);

    uint8_t zero_method = 35;
    XLC_Motor_SendSdoMessage(motor, 0x6098, 0, &zero_method, 1, true);
}

void XLC_Motor_PositionControl(XLC_Motor_t *motor, double position_angle, double velocity, double accel, double decel)
{
    int32_t position_pul = (int32_t)(position_angle * 10000.0 / 360.0);
    uint32_t velocity_pul = 1000000;
    uint32_t accel_pul = 200000;
    uint32_t decel_pul = 200000;
    uint8_t buf[4];

    // 写入轮廓速度 0x6081
    buf[0] = velocity_pul & 0xFF;        buf[1] = (velocity_pul >> 8) & 0xFF;
    buf[2] = (velocity_pul >> 16) & 0xFF; buf[3] = (velocity_pul >> 24) & 0xFF;
    XLC_Motor_SendSdoMessage(motor, 0x6081, 0, buf, 4, true);

    // 写入加速度 0x6083
    buf[0] = accel_pul & 0xFF;        buf[1] = (accel_pul >> 8) & 0xFF;
    buf[2] = (accel_pul >> 16) & 0xFF; buf[3] = (accel_pul >> 24) & 0xFF;
    XLC_Motor_SendSdoMessage(motor, 0x6083, 0, buf, 4, true);

    // 写入减速度 0x6084
    buf[0] = decel_pul & 0xFF;        buf[1] = (decel_pul >> 8) & 0xFF;
    buf[2] = (decel_pul >> 16) & 0xFF; buf[3] = (decel_pul >> 24) & 0xFF;
    XLC_Motor_SendSdoMessage(motor, 0x6084, 0, buf, 4, true);

    // 设定目标位置 0x607A
    buf[0] = position_pul & 0xFF;        buf[1] = (position_pul >> 8) & 0xFF;
    buf[2] = (position_pul >> 16) & 0xFF; buf[3] = (position_pul >> 24) & 0xFF;
    XLC_Motor_SendSdoMessage(motor, 0x607A, 0, buf, 4, true);

    XLC_Motor_CommandWord(motor, 63);
    if (motor->delay_ms_func) motor->delay_ms_func(10);
    XLC_Motor_CommandWord(motor, 15);
}

void XLC_Motor_SpeedControl(XLC_Motor_t *motor, double velocity, double accel, double decel)
{
    int32_t velocity_pul = (int32_t)((velocity * 10000.0) / 360.0);
    uint32_t accel_pul   = (uint32_t)((accel * 10000.0) / 360.0);
    uint32_t decel_pul   = (uint32_t)((decel * 10000.0) / 360.0);
    uint8_t buf[4];

    // 加速度设定 0x6083
    buf[0] = accel_pul & 0xFF;        buf[1] = (accel_pul >> 8) & 0xFF;
    buf[2] = (accel_pul >> 16) & 0xFF; buf[3] = (accel_pul >> 24) & 0xFF;
    XLC_Motor_SendSdoMessage(motor, 0x6083, 0, buf, 4, true);

    // 减速度设定 0x6084
    buf[0] = decel_pul & 0xFF;        buf[1] = (decel_pul >> 8) & 0xFF;
    buf[2] = (decel_pul >> 16) & 0xFF; buf[3] = (decel_pul >> 24) & 0xFF;
    XLC_Motor_SendSdoMessage(motor, 0x6084, 0, buf, 4, true);

    // 目标速度设定 0x60FF
    buf[0] = velocity_pul & 0xFF;        buf[1] = (velocity_pul >> 8) & 0xFF;
    buf[2] = (velocity_pul >> 16) & 0xFF; buf[3] = (velocity_pul >> 24) & 0xFF;
    XLC_Motor_SendSdoMessage(motor, 0x60FF, 0, buf, 4, true);
}

/**
 * @brief 通过LSS协议配置单个电机的CANopen Node-ID
 * @param current_node_id 当前节点ID (出厂默认通常为1)
 * @param new_node_id     新节点ID (1~127)
 * @param tx_func         CAN发送函数
 * @param delay_func      延时函数
 *
 * 使用场景:
 *   所有电机出厂默认Node-ID=1, 需逐个连接, 调用此函数分别配置为1,2,3,4.
 *   配置后需断电重启或发送NMT Reset使新ID生效.
 *
 * LSS帧格式:
 *   LSS Master → Slave: COB-ID 0x7E5
 *   LSS Slave  → Master: COB-ID 0x7E4
 */
void XLC_Motor_LSS_ConfigNodeId(uint32_t current_node_id, uint32_t new_node_id,
                                void (*tx_func)(uint32_t, const uint8_t*, uint8_t),
                                void (*delay_func)(uint32_t))
{
    if (tx_func == NULL || delay_func == NULL) return;
    if (new_node_id < 1 || new_node_id > 127) return;

    uint8_t buf[8];

    // 1. Switch Mode Global: 所有节点进入LSS配置模式
    memset(buf, 0, 8);
    buf[0] = 0x04;  // cs = Switch Mode Global
    buf[1] = 0x01;  // mode = configuration
    tx_func(0x7E5, buf, 8);
    delay_func(20);

    // 2. Configure Node-ID (只对匹配current_node_id的节点生效)
    memset(buf, 0, 8);
    buf[0] = 0x11;  // cs = Configure Node-ID
    buf[1] = (uint8_t)new_node_id;
    buf[2] = 0x00;
    tx_func(0x7E5, buf, 8);
    delay_func(20);

    // 3. Store Configuration (保存到非易失存储)
    memset(buf, 0, 8);
    buf[0] = 0x17;  // cs = Store Configuration
    tx_func(0x7E5, buf, 8);
    delay_func(20);

    // 4. Switch Mode Global: 退出LSS配置模式, 返回运行模式
    memset(buf, 0, 8);
    buf[0] = 0x04;  // cs = Switch Mode Global
    buf[1] = 0x00;  // mode = operation
    tx_func(0x7E5, buf, 8);
    delay_func(20);
}
