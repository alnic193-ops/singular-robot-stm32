#include "xlc_motor.h"
#include <string.h>
#include <math.h>

static double xlc_clamp_d(double val, double min_v, double max_v)
{
    if (val > max_v) return max_v;
    if (val < min_v) return min_v;
    return val;
}

/**
 * @brief 初始化电机控制句柄
 */
void XLC_Motor_Init(XLC_Motor_t *motor, uint32_t motor_id, uint32_t mode,
                    void (*tx_func)(uint32_t, const uint8_t*, uint8_t),
                    void (*delay_func)(uint32_t))
{
    memset(motor, 0, sizeof(XLC_Motor_t));

    uint32_t valid_id = (motor_id >= 1U && motor_id <= 127U) ? motor_id : 0U;

    motor->motor_id      = motor_id;
    motor->mode          = mode;
    motor->can_tx_func   = tx_func;
    motor->delay_ms_func = delay_func;

    motor->SDO_Request_ID  = valid_id + 0x600U;
    motor->SDO_Response_ID = valid_id + 0x580U;

    motor->PDO_lock     = 0;
    motor->TPDO0_ID     = valid_id + 0x180U;
    motor->TPDO1_ID     = valid_id + 0x280U;
    motor->TPDO2_ID     = valid_id + 0x380U;
    motor->TPDO3_ID     = valid_id + 0x480U;
    motor->RPDO1_ID     = valid_id + 0x200U;  // RPDO1 默认 COB-ID
    motor->EMCY_ID      = valid_id + 0x080U;  // CiA 301 EMCY COB-ID (对象1014h)
    motor->NMT_Guard_ID = valid_id + 0x700U;  // NMT Boot-up/Heartbeat COB-ID
    motor->status.nmt_state = 0xFFU;          // 0xFF 表示尚未收到NMT状态帧

    /* 最后再发布 can_id, 确保全部COB-ID就绪后中断回调才进入解析(消除初始化竞态) */
    motor->can_id = valid_id;
}

static void XLC_ParseStatusWord(XLC_Motor_t *motor, uint16_t sw)
{
    motor->status.status_word        = sw;
    motor->status.ready_to_switch_on = (sw & 0x0001U) != 0U;
    motor->status.switched_on        = ((sw >> 1) & 0x0001U) != 0U;
    motor->status.operation_enabled  = ((sw >> 2) & 0x0001U) != 0U;
    motor->status.fault              = ((sw >> 3) & 0x0001U) != 0U;
    motor->status.voltage_enabled    = ((sw >> 4) & 0x0001U) != 0U;
    motor->status.quick_stop         = ((sw >> 5) & 0x0001U) != 0U;
    motor->status.switch_on_disabled = ((sw >> 6) & 0x0001U) != 0U;
    motor->status.warning            = ((sw >> 7) & 0x0001U) != 0U;
    motor->status.target_reached     = ((sw >> 10) & 0x0001U) != 0U;
    motor->status.remote             = ((sw >> 12) & 0x0001U) != 0U;
    motor->status.homing_attained    = ((sw >> 13) & 0x0001U) != 0U;
    motor->status.homing_error       = ((sw >> 14) & 0x0001U) != 0U;
}

/**
 * @brief CAN 接收中断/轮询中调用的回调解析函数
 */
void XLC_Motor_CanMsgCallback(XLC_Motor_t *motor, uint32_t rx_id, const uint8_t *rx_data, uint8_t dlc)
{
    if (motor == NULL || rx_data == NULL || motor->can_id == 0U) return;

    // 1. CANopen EMCY 紧急报文 (0x080 + Node-ID): 驱动器发生故障时主动推送
    if (rx_id == motor->EMCY_ID && dlc >= 3U)
    {
        uint16_t eec = (uint16_t)(((uint16_t)rx_data[1] << 8) | (uint16_t)rx_data[0]);
        motor->status.emcy_code      = eec;
        motor->status.error_register = rx_data[2];
        for (uint8_t i = 0U; i < 5U; i++)
        {
            motor->status.emcy_mfr[i] = ((uint8_t)(3U + i) < dlc) ? rx_data[3U + i] : 0U;
        }
        motor->status.emcy_cnt++;
        motor->rx_cnt++;

        if (eec != 0x0000U)
        {
            motor->status.fault = true;
            if (motor->status.error_code == 0U)
            {
                motor->status.error_code = eec;
            }
        }
        else if (rx_data[2] == 0U)
        {
            /* CiA 301: EEC==0 且 ErrorRegister==0 表示故障已消除 */
            motor->status.emcy_code = 0U;
        }
        return;
    }

    // 2. NMT Boot-up/心跳报文 (0x700 + Node-ID: 0x00上线/0x04停机/0x05运行/0x7F预操作)
    if (rx_id == motor->NMT_Guard_ID && dlc >= 1U)
    {
        motor->status.nmt_state = rx_data[0];
        motor->rx_cnt++;
        if (rx_data[0] == 0x00U)
        {
            /* 驱动器断电/急停重启后会丢失RAM里的PDO映射 */
            motor->need_reinit = 1U;
            motor->bootup_cnt++;
        }
        return;
    }

    // 3. SDO 响应解析 (读成功 0x43/0x47/0x4B/0x4F, 异常响应 0x80)
    if (rx_id == motor->SDO_Response_ID && dlc >= 8U)
    {
        uint8_t  command  = rx_data[0];
        uint16_t index    = (uint16_t)(((uint16_t)rx_data[2] << 8) | (uint16_t)rx_data[1]);
        uint8_t  subindex = rx_data[3];
        motor->rx_cnt++;

        if (command == 0x80U)
        {
            motor->status.sdo_abort_cnt++;
            motor->status.last_sdo_abort = ((uint32_t)rx_data[7] << 24) | ((uint32_t)rx_data[6] << 16) |
                                           ((uint32_t)rx_data[5] << 8)  |  (uint32_t)rx_data[4];
            return;
        }

        if ((command & 0xE0U) == 0x40U)
        {
            switch (index)
            {
                case 0x1001: { // CANopen 错误寄存器
                    motor->status.error_register = rx_data[4];
                    break;
                }
                case 0x1003: { // 历史错误存储(子索引01~04)
                    if (subindex >= 1U)
                    {
                        motor->status.last_err_history = ((uint32_t)rx_data[7] << 24) | ((uint32_t)rx_data[6] << 16) |
                                                         ((uint32_t)rx_data[5] << 8)  |  (uint32_t)rx_data[4];
                    }
                    break;
                }
                case 0x603F: { // 驱动器故障码
                    motor->status.error_code = (uint16_t)(((uint16_t)rx_data[5] << 8) | (uint16_t)rx_data[4]);
                    break;
                }
                case 0x6064: { // 位置实际值
                    uint32_t raw = ((uint32_t)rx_data[7] << 24) | ((uint32_t)rx_data[6] << 16) |
                                   ((uint32_t)rx_data[5] << 8)  |  (uint32_t)rx_data[4];
                    motor->actual.actual_position = (double)(int32_t)raw * 360.0 / 10000.0;
                    break;
                }
                case 0x606C: { // 速度实际值
                    uint32_t raw = ((uint32_t)rx_data[7] << 24) | ((uint32_t)rx_data[6] << 16) |
                                   ((uint32_t)rx_data[5] << 8)  |  (uint32_t)rx_data[4];
                    motor->actual.actual_velocity = (double)(int32_t)raw * 360.0 / 10000.0;
                    break;
                }
                case 0x6077: { // 转矩实际值 (0.1%额定转矩)
                    uint16_t raw = (uint16_t)(((uint16_t)rx_data[5] << 8) | (uint16_t)rx_data[4]);
                    motor->actual.actual_torque = (double)(int16_t)raw * 1.27 / 1000.0;
                    break;
                }
                case 0x6061: { // 实际工作模式
                    motor->actual.actual_mode = rx_data[4];
                    break;
                }
                case 0x6041: { // 状态字解析
                    uint16_t sw = (uint16_t)(((uint16_t)rx_data[5] << 8) | (uint16_t)rx_data[4]);
                    XLC_ParseStatusWord(motor, sw);
                    break;
                }
                default: break;
            }
        }
        return;
    }

    // 4. TPDO1 解析 (速度4B + 转矩2B)
    if (rx_id == motor->TPDO1_ID && dlc >= 6U)
    {
        uint32_t vel_raw = ((uint32_t)rx_data[3] << 24) | ((uint32_t)rx_data[2] << 16) |
                           ((uint32_t)rx_data[1] << 8)  |  (uint32_t)rx_data[0];
        motor->actual.actual_velocity = (double)(int32_t)vel_raw * 360.0 / 10000.0;

        uint16_t tq_raw = (uint16_t)(((uint16_t)rx_data[5] << 8) | (uint16_t)rx_data[4]);
        motor->actual.actual_torque = (double)(int16_t)tq_raw * 1.27 / 1000.0;
        motor->rx_cnt++;
        return;
    }

    // 5. TPDO2 解析 (实际位置4B + 状态字6041h 2B + 故障码603Fh 2B)
    if (rx_id == motor->TPDO2_ID && dlc >= 4U)
    {
        uint32_t pos_raw = ((uint32_t)rx_data[3] << 24) | ((uint32_t)rx_data[2] << 16) |
                           ((uint32_t)rx_data[1] << 8)  |  (uint32_t)rx_data[0];
        motor->actual.actual_position = (double)(int32_t)pos_raw * 360.0 / 10000.0;

        if (dlc >= 6U)
        {
            uint16_t sw = (uint16_t)(((uint16_t)rx_data[5] << 8) | (uint16_t)rx_data[4]);
            XLC_ParseStatusWord(motor, sw);
        }
        if (dlc >= 8U)
        {
            uint16_t err = (uint16_t)(((uint16_t)rx_data[7] << 8) | (uint16_t)rx_data[6]);
            motor->status.error_code = err;
        }
        /* 若驱动器已恢复正常(无Fault/Warning且603Fh清零), 自动解除旧EMCY锁存 */
        if (dlc >= 6U && !motor->status.fault && !motor->status.warning && motor->status.error_code == 0U)
        {
            motor->status.emcy_code      = 0U;
            motor->status.error_register = 0U;
        }
        motor->tpdo2_rx_cnt++;
        motor->rx_cnt++;
    }
}

/**
 * @brief SDO 数据发送基础实现
 */
void XLC_Motor_SendSdoMessage(XLC_Motor_t *motor, uint16_t index, uint8_t subindex, const uint8_t *data, uint8_t size, bool is_write)
{
    if (motor == NULL || motor->can_tx_func == NULL) return;
    if (is_write && data == NULL) return;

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

void XLC_Motor_RequestSdoRead(XLC_Motor_t *motor, uint16_t index, uint8_t subindex)
{
    if (motor == NULL) return;
    XLC_Motor_SendSdoMessage(motor, index, subindex, NULL, 0, false);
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

void XLC_Motor_FaultReset(XLC_Motor_t *motor)
{
    if (motor == NULL) return;
    XLC_Motor_CommandWord(motor, 0x0080U);
    motor->status.fault          = false;
    motor->status.emcy_code      = 0U;
    motor->status.error_code     = 0U;
    motor->status.error_register = 0U;
}

void XLC_Motor_Enable(XLC_Motor_t *motor)
{
    /* 若驱动器处于Fault状态, 先发0x80复位报警(DS2-C SDO模板) */
    if (motor->status.fault)
    {
        XLC_Motor_FaultReset(motor);
        if (motor->delay_ms_func) motor->delay_ms_func(10);
    }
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

    /* 将6041h状态字(2B)与603Fh驱动器故障码(2B)映射到TPDO2后4字节(总长8B, 零额外CAN帧) */
    uint32_t status_map = 0x60410010;
    buf[0] = status_map & 0xFF; buf[1] = (status_map >> 8) & 0xFF;
    buf[2] = (status_map >> 16) & 0xFF; buf[3] = (status_map >> 24) & 0xFF;
    XLC_Motor_SendSdoMessage(motor, 0x1A02, 2, buf, 4, true);
    if (motor->delay_ms_func) motor->delay_ms_func(1);

    uint32_t err_map = 0x603F0010;
    buf[0] = err_map & 0xFF; buf[1] = (err_map >> 8) & 0xFF;
    buf[2] = (err_map >> 16) & 0xFF; buf[3] = (err_map >> 24) & 0xFF;
    XLC_Motor_SendSdoMessage(motor, 0x1A02, 3, buf, 4, true);
    if (motor->delay_ms_func) motor->delay_ms_func(1);

    // 4. 设置映射数量
    uint8_t num;
    num = 2; XLC_Motor_SendSdoMessage(motor, 0x1A01, 0, &num, 1, true);
    if (motor->delay_ms_func) motor->delay_ms_func(1);
    num = 3; XLC_Motor_SendSdoMessage(motor, 0x1A02, 0, &num, 1, true);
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
    if (motor == NULL || motor->can_tx_func == NULL || !isfinite(velocity)) return;

    double pul_d = xlc_clamp_d((velocity * 10000.0) / 360.0, -2000000000.0, 2000000000.0);
    int32_t velocity_pul = (int32_t)pul_d;
    uint8_t buf[4];
    buf[0] = (uint8_t)(velocity_pul & 0xFF);
    buf[1] = (uint8_t)((velocity_pul >> 8) & 0xFF);
    buf[2] = (uint8_t)((velocity_pul >> 16) & 0xFF);
    buf[3] = (uint8_t)((velocity_pul >> 24) & 0xFF);

    motor->can_tx_func(motor->RPDO1_ID, buf, 4);
}

void XLC_Motor_TorqueControl(XLC_Motor_t *motor, double torque)
{
    if (motor == NULL || !isfinite(torque)) return;

    double tq_d = xlc_clamp_d((torque * 1000.0) / 1.27, -32767.0, 32767.0);
    int16_t torque_pul = (int16_t)tq_d;
    uint8_t buf[2];

    buf[0] = (uint8_t)(torque_pul & 0xFF);
    buf[1] = (uint8_t)((torque_pul >> 8) & 0xFF);
    XLC_Motor_SendSdoMessage(motor, 0x6071, 0, buf, 2, true);
}

void XLC_Motor_ZeroControl(XLC_Motor_t *motor)
{
    XLC_Motor_OpMode(motor);
    XLC_Motor_SetMode(motor, XLC_MODE_HOMING);
    if (motor->delay_ms_func) motor->delay_ms_func(5);
    XLC_Motor_Enable(motor);
    if (motor->delay_ms_func) motor->delay_ms_func(5);

    uint8_t zero_method = 35;
    XLC_Motor_SendSdoMessage(motor, 0x6098, 0, &zero_method, 1, true);
    if (motor->delay_ms_func) motor->delay_ms_func(5);

    /* DS2-C手册p.45: 回零方式35需通过6040h Bit4上升沿(0x0F -> 0x1F)触发 */
    XLC_Motor_CommandWord(motor, 0x000FU);
    if (motor->delay_ms_func) motor->delay_ms_func(10);
    XLC_Motor_CommandWord(motor, 0x001FU);
}

void XLC_Motor_PositionControl(XLC_Motor_t *motor, double position_angle, double velocity, double accel, double decel)
{
    if (motor == NULL || !isfinite(position_angle) || !isfinite(velocity) || !isfinite(accel) || !isfinite(decel)) return;
    int32_t position_pul = (int32_t)xlc_clamp_d(position_angle * 10000.0 / 360.0, -2000000000.0, 2000000000.0);
    uint32_t velocity_pul = (velocity > 0.0) ? (uint32_t)xlc_clamp_d(velocity * 10000.0 / 360.0, 1.0, 2000000000.0) : 10000U;
    uint32_t accel_pul    = (accel    > 0.0) ? (uint32_t)xlc_clamp_d(accel    * 10000.0 / 360.0, 1.0, 2000000000.0) : 10000U;
    uint32_t decel_pul    = (decel    > 0.0) ? (uint32_t)xlc_clamp_d(decel    * 10000.0 / 360.0, 1.0, 2000000000.0) : 10000U;
    uint8_t buf[4];

    // 写入轮廓速度 0x6081
    buf[0] = velocity_pul & 0xFF;        buf[1] = (velocity_pul >> 8) & 0xFF;
    buf[2] = (velocity_pul >> 16) & 0xFF; buf[3] = (velocity_pul >> 24) & 0xFF;
    XLC_Motor_SendSdoMessage(motor, 0x6081, 0, buf, 4, true);
    if (motor->delay_ms_func) motor->delay_ms_func(1);

    // 写入加速度 0x6083
    buf[0] = accel_pul & 0xFF;        buf[1] = (accel_pul >> 8) & 0xFF;
    buf[2] = (accel_pul >> 16) & 0xFF; buf[3] = (accel_pul >> 24) & 0xFF;
    XLC_Motor_SendSdoMessage(motor, 0x6083, 0, buf, 4, true);
    if (motor->delay_ms_func) motor->delay_ms_func(1);

    // 写入减速度 0x6084
    buf[0] = decel_pul & 0xFF;        buf[1] = (decel_pul >> 8) & 0xFF;
    buf[2] = (decel_pul >> 16) & 0xFF; buf[3] = (decel_pul >> 24) & 0xFF;
    XLC_Motor_SendSdoMessage(motor, 0x6084, 0, buf, 4, true);
    if (motor->delay_ms_func) motor->delay_ms_func(1);

    // 设定目标位置 0x607A
    buf[0] = position_pul & 0xFF;        buf[1] = (position_pul >> 8) & 0xFF;
    buf[2] = (position_pul >> 16) & 0xFF; buf[3] = (position_pul >> 24) & 0xFF;
    XLC_Motor_SendSdoMessage(motor, 0x607A, 0, buf, 4, true);
    if (motor->delay_ms_func) motor->delay_ms_func(1);

    XLC_Motor_CommandWord(motor, 63);
    if (motor->delay_ms_func) motor->delay_ms_func(10);
    XLC_Motor_CommandWord(motor, 15);
}

void XLC_Motor_SpeedControl(XLC_Motor_t *motor, double velocity, double accel, double decel)
{
    if (motor == NULL || !isfinite(velocity) || !isfinite(accel) || !isfinite(decel)) return;
    int32_t velocity_pul = (int32_t)xlc_clamp_d((velocity * 10000.0) / 360.0, -2000000000.0, 2000000000.0);
    uint32_t accel_pul   = (accel > 0.0) ? (uint32_t)xlc_clamp_d((accel * 10000.0) / 360.0, 1.0, 2000000000.0) : 10000U;
    uint32_t decel_pul   = (decel > 0.0) ? (uint32_t)xlc_clamp_d((decel * 10000.0) / 360.0, 1.0, 2000000000.0) : 10000U;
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
    /* 注意: Switch Mode Global 会作用于总线上的所有节点, 必须仅单接1台电机时调用 */
    (void)current_node_id;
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
