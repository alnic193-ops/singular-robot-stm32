#include "fun_test_task.h"
#include "arm_task.h"
#include "chassis_task.h"
#include "usart.h"
#include "main.h"
#include "fdcan.h"
#include "can_bsp.h"
#include <string.h>
#include <math.h>

#include "usbd_cdc_if.h"

extern USBD_HandleTypeDef hUsbDeviceHS;

/* === USB 串口无锁环形缓冲区 (ISR写入, FunTest任务消费) === */
#define COMM_RX_RING_SIZE       512U
#define COMM_RX_RING_MASK       (COMM_RX_RING_SIZE - 1U)
#define COMM_TIMEOUT_MS         500U

/* === USB 上行电机错误/状态总报帧(FuncCode=0x81, 固定50字节, 单USB包直发) === */
#define COMM_TX_FUNC_MOTOR_ERR  0x81U
#define COMM_TX_PAYLOAD_LEN     44U
#define COMM_TX_FRAME_LEN       50U   // 2B头 + 1B功能码 + 1B长度 + 44B载荷 + 1B CRC8 + 1B尾
#define COMM_TX_PERIOD_MS       200U  // 稳态周期 5Hz
#define COMM_TX_MIN_EVENT_MS    50U   // 状态变化立即发送最小间隔(限速<=20Hz)

static uint8_t           comm_rx_ring[COMM_RX_RING_SIZE];
static volatile uint16_t comm_rx_head  = 0U;
static volatile uint16_t comm_rx_tail  = 0U;
static volatile uint8_t  comm_rx_ready = 0U;  // 电机初始化完成后才开放入队, 避免上电2.3s内缓冲溢出

volatile uint8_t  g_comm_timeout         = 0U;
volatile uint32_t g_comm_rx_overflow_cnt = 0U;
volatile uint32_t g_comm_bad_float_cnt   = 0U;
volatile uint32_t g_comm_tx_cnt          = 0U;
volatile uint32_t g_comm_tx_busy_cnt     = 0U;
uint8_t           g_comm_tx_last_frame[COMM_TX_FRAME_LEN];

static uint8_t  comm_has_received = 0U;
static uint32_t comm_last_rx_tick = 0U;

static uint8_t  comm_tx_seq        = 0U;
static uint8_t  comm_tx_has_sent   = 0U;
static uint32_t comm_last_tx_tick  = 0U;
static uint8_t  comm_last_tx_sig[39];

#define U1_RX_LEN   5
#define U5_RX_LEN   5
#define U7_RX_LEN   5
#define U10_RX_LEN  5

uint8_t u1Rx[U1_RX_LEN];
uint8_t u1RxFlag = 0;

uint8_t u5Rx[U5_RX_LEN];
uint8_t u5RxFlag = 0;

uint8_t u7Rx[U7_RX_LEN];
uint8_t u7RxFlag = 0;

uint8_t u10Rx[U10_RX_LEN];
uint8_t u10RxFlag = 0;


void Comm_RxPushFromISR(const uint8_t *buf, uint32_t len)
{
    if (!comm_rx_ready || buf == NULL || len == 0U) return;

    uint16_t head = comm_rx_head;
    uint16_t tail = comm_rx_tail;

    for (uint32_t i = 0U; i < len; i++)
    {
        uint16_t next = (uint16_t)((head + 1U) & COMM_RX_RING_MASK);
        if (next == tail)
        {
            g_comm_rx_overflow_cnt++;
            break;
        }
        comm_rx_ring[head] = buf[i];
        head = next;
    }
    __DMB();
    comm_rx_head = head;
}

static void Comm_ProcessRxRing(void)
{
    uint8_t  tmp[64];
    uint16_t tail = comm_rx_tail;
    uint16_t head = comm_rx_head;
    __DMB();

    while (tail != head)
    {
        uint32_t n = 0U;
        while (tail != head && n < sizeof(tmp))
        {
            tmp[n++] = comm_rx_ring[tail];
            tail = (uint16_t)((tail + 1U) & COMM_RX_RING_MASK);
        }
        __DMB();
        comm_rx_tail = tail;
        Chassis_Parse_Buffer(tmp, n);

        head = comm_rx_head;
        __DMB();
    }
}

static void Comm_CheckTimeout(void)
{
    if (!comm_has_received) return;

    uint8_t usb_disconnected = (hUsbDeviceHS.dev_state != USBD_STATE_CONFIGURED) ? 1U : 0U;
    uint8_t rx_timed_out     = ((uint32_t)(HAL_GetTick() - comm_last_rx_tick) > COMM_TIMEOUT_MS) ? 1U : 0U;

    if (usb_disconnected || rx_timed_out)
    {
        g_comm_timeout = 1U;

        /* 通信断开/超时: 底盘与水泵安全停机(机械臂保持当前位姿, 避免断使能后重力下坠) */
        g_cmd_vx = 0.0;
        g_cmd_vy = 0.0;
        g_cmd_wz = 0.0;
        g_chassis_enable = 0U;

        g_pump_speed  = 0.0f;
        g_pump_enable = 0U;
    }
}

/* 标准 CRC-8 (多项式 0x07, 初值 0x00, 无反转/异或), 覆盖 FuncCode + Len + Payload */
static uint8_t Comm_CalcCrc8(const uint8_t *data, uint32_t len)
{
    uint8_t crc = 0x00U;
    for (uint32_t i = 0U; i < len; i++)
    {
        crc ^= data[i];
        for (uint8_t b = 0U; b < 8U; b++)
        {
            if (crc & 0x80U)
            {
                crc = (uint8_t)((crc << 1) ^ 0x07U);
            }
            else
            {
                crc = (uint8_t)(crc << 1);
            }
        }
    }
    return crc;
}

/**
 * @brief  打包并上报全部7台电机错误与在线状态(STM32 → 上位机, USB CDC)
 *
 * 帧格式(固定50字节, 单个64B USB包直发):
 *   [0..1]   0xFF 0xEE            帧头
 *   [2]      0x81                 功能码(电机错误与状态总报)
 *   [3]      44 (0x2C)            Payload字节数
 *   [4]      seq                  递增帧序号(0..255)
 *   [5]      sys_flags            b0:任意Fault b1:任意Warning b2:任意掉线 b3:通信超时
 *                                 b4:CAN1 BusOff b5:CAN2 BusOff b6:底盘使能 b7:机械臂使能
 *   [6]      can1_busoff_cnt      FDCAN1 Bus-Off计数(饱和255)
 *   [7]      can2_busoff_cnt      FDCAN2 Bus-Off计数(饱和255)
 *   [8]      motor_fault_mask     b0..3底盘1..4 b4水泵 b5臂Pitch b6臂Roll b7水泵使能
 *   [9]      motor_offline_mask   b0..6同上(1=掉线,0=在线) b7=0
 *   [10..39] 5x XLC (每台6B):     flags(1B) err_reg_1001h(1B) err_code_603Fh(2B LE) emcy_code(2B LE)
 *   [40..47] 2x DM  (每台4B):     flags(1B) err_code(1B) temp_mos(int8) temp_rotor(int8)
 *   [48]     CRC8                 poly=0x07 init=0x00 覆盖[2..47]
 *   [49]     0xFF                 帧尾
 */
static void Comm_ReportMotorStatus(void)
{
    if (hUsbDeviceHS.dev_state != USBD_STATE_CONFIGURED) return;

    uint8_t frame[COMM_TX_FRAME_LEN];
    uint8_t sig[39];

    uint8_t any_fault   = 0U;
    uint8_t any_warning = 0U;
    uint8_t any_offline = 0U;
    uint8_t fault_mask  = 0U;
    uint8_t offline_mask = 0U;

    /* 1. 填充5台XLC伺服(0..3底盘轮ID 1..4, 4水泵ID 6) */
    for (uint8_t i = 0U; i < XLC_MOTOR_COUNT; i++)
    {
        XLC_Health_t xh;
        Chassis_GetMotorHealth(i, &xh);

        uint8_t flags = 0U;
        if (xh.online)      flags |= (1U << 0);
        if (xh.op_enabled)  flags |= (1U << 1);
        if (xh.fault)       flags |= (1U << 2);
        if (xh.warning)     flags |= (1U << 3);
        if (xh.emcy_active) flags |= (1U << 4);
        if (xh.sdo_abort)   flags |= (1U << 5);

        if (xh.fault)    { any_fault   = 1U; fault_mask   |= (uint8_t)(1U << i); }
        if (xh.warning)  { any_warning = 1U; }
        if (!xh.online)  { any_offline = 1U; offline_mask |= (uint8_t)(1U << i); }

        uint8_t off = (uint8_t)(10U + i * 6U);
        frame[off + 0U] = flags;
        frame[off + 1U] = xh.error_register;
        frame[off + 2U] = (uint8_t)(xh.error_code & 0xFFU);
        frame[off + 3U] = (uint8_t)((xh.error_code >> 8) & 0xFFU);
        frame[off + 4U] = (uint8_t)(xh.emcy_code & 0xFFU);
        frame[off + 5U] = (uint8_t)((xh.emcy_code >> 8) & 0xFFU);
    }

    /* 2. 填充2台达妙DM电机(0:Pitch ID=1, 1:Roll ID=2) */
    for (uint8_t j = 0U; j < ARM_JOINT_COUNT; j++)
    {
        DM_Health_t dh;
        Arm_GetMotorHealth(j, &dh);

        uint8_t flags = 0U;
        if (dh.online)                            flags |= (1U << 0);
        if (dh.enabled)                           flags |= (1U << 1);
        if (dh.fault)                             flags |= (1U << 2);
        if ((dh.param_synced & 0x07U) == 0x07U)   flags |= (1U << 3);

        uint8_t bit = (uint8_t)(5U + j);
        if (dh.fault)   { any_fault   = 1U; fault_mask   |= (uint8_t)(1U << bit); }
        if (!dh.online) { any_offline = 1U; offline_mask |= (uint8_t)(1U << bit); }

        uint8_t off = (uint8_t)(40U + j * 4U);
        frame[off + 0U] = flags;
        frame[off + 1U] = dh.error_code;
        frame[off + 2U] = (uint8_t)dh.temp_mos;
        frame[off + 3U] = (uint8_t)dh.temp_rotor;
    }

    if (g_pump_enable) fault_mask |= (1U << 7);

    uint8_t sys_flags = 0U;
    if (any_fault)             sys_flags |= (1U << 0);
    if (any_warning)           sys_flags |= (1U << 1);
    if (any_offline)           sys_flags |= (1U << 2);
    if (g_comm_timeout)        sys_flags |= (1U << 3);
    if (g_can1_busoff_cnt > 0) sys_flags |= (1U << 4);
    if (g_can2_busoff_cnt > 0) sys_flags |= (1U << 5);
    if (g_chassis_enable)      sys_flags |= (1U << 6);
    if (g_arm_enable)          sys_flags |= (1U << 7);

    uint8_t c1_bo = (g_can1_busoff_cnt > 255U) ? 255U : (uint8_t)g_can1_busoff_cnt;
    uint8_t c2_bo = (g_can2_busoff_cnt > 255U) ? 255U : (uint8_t)g_can2_busoff_cnt;

    frame[0] = 0xFFU;
    frame[1] = 0xEEU;
    frame[2] = COMM_TX_FUNC_MOTOR_ERR;
    frame[3] = COMM_TX_PAYLOAD_LEN;
    frame[4] = comm_tx_seq;
    frame[5] = sys_flags;
    frame[6] = c1_bo;
    frame[7] = c2_bo;
    frame[8] = fault_mask;
    frame[9] = offline_mask;
    frame[48] = Comm_CalcCrc8(&frame[2], 46U);
    frame[49] = 0xFFU;
    memcpy(g_comm_tx_last_frame, frame, COMM_TX_FRAME_LEN);

    /* 3. 提取状态变化签名(不含seq与温度, 避免±1℃抖动触发高频发帧) */
    sig[0] = sys_flags;
    sig[1] = c1_bo;
    sig[2] = c2_bo;
    sig[3] = fault_mask;
    sig[4] = offline_mask;
    memcpy(&sig[5], &frame[10], 30U);
    sig[35] = frame[40];
    sig[36] = frame[41];
    sig[37] = frame[44];
    sig[38] = frame[45];

    uint32_t now     = HAL_GetTick();
    uint32_t elapsed = (uint32_t)(now - comm_last_tx_tick);
    uint8_t  changed = (!comm_tx_has_sent || memcmp(sig, comm_last_tx_sig, sizeof(sig)) != 0) ? 1U : 0U;

    uint8_t should_send = 0U;
    if (!comm_tx_has_sent)
    {
        should_send = 1U;
    }
    else if (changed && elapsed >= COMM_TX_MIN_EVENT_MS)
    {
        should_send = 1U;
    }
    else if (elapsed >= COMM_TX_PERIOD_MS)
    {
        should_send = 1U;
    }

    if (should_send)
    {
        uint8_t res = CDC_Transmit_HS(frame, COMM_TX_FRAME_LEN);
        if (res == USBD_OK)
        {
            comm_tx_seq++;
            g_comm_tx_cnt++;
            comm_tx_has_sent  = 1U;
            comm_last_tx_tick = now;
            memcpy(comm_last_tx_sig, sig, sizeof(sig));
        }
        else if (res == USBD_BUSY)
        {
            g_comm_tx_busy_cnt++;
        }
    }
}

/**
 * @brief  串口协议解析(上位机 → STM32)
 *
 * 协议格式: 0xFF 0xEE [FuncCode] [Payload N字节] 0xFF
 *   FuncCode=0x01: N=1,  底盘使能
 *   FuncCode=0x02: N=25, 底盘速度(3个double + 1B填充)
 *   FuncCode=0x03: N=1,  Arm使能
 *   FuncCode=0x04: N=1,  Pump使能
 *   FuncCode=0x05: N=16, Arm角度(4个float: yaw/roll/yaw_v/roll_v)
 *   FuncCode=0x06: N=4,  Pump速度(1个float)
 *   FuncCode=0x07: N=1,  预留清除电机故障(位图: b0..3底盘1..4, b4水泵, b5臂Pitch, b6臂Roll; 0x7F/0xFF全部)
 */
void Chassis_Parse_Buffer(uint8_t* buf, uint32_t len)
{
    static int state = 0;
    static uint8_t func_code = 0;
    static uint8_t raw_payload[32];
    static int data_len = 0;
    static int data_cnt = 0;

    for (uint32_t i = 0; i < len; i++)
    {
        uint8_t byte = buf[i];

        switch (state)
        {
            case 0: // 帧头1: 0xFF
                if (byte == 0xFF) state = 1;
                break;

            case 1: // 帧头2: 0xEE
                if (byte == 0xEE) state = 2;
                else if (byte == 0xFF) state = 1; // 连续0xFF保持等待0xEE, 防止吞帧头
                else state = 0;
                break;

            case 2: // 功能码
                func_code = byte;
                data_cnt = 0;

                if (func_code == 0x01)      { data_len = 1;  state = 3; }
                else if (func_code == 0x02) { data_len = 25; state = 3; }
                else if (func_code == 0x03) { data_len = 1;  state = 3; }
                else if (func_code == 0x04) { data_len = 1;  state = 3; }
                else if (func_code == 0x05) { data_len = 16; state = 3; }
                else if (func_code == 0x06) { data_len = 4;  state = 3; }
                else if (func_code == 0x07) { data_len = 1;  state = 3; }
                else if (byte == 0xFF)      { state = 1; }
                else                        { state = 0; }
                break;

            case 3: // 收集Payload
                if (data_cnt < 32) raw_payload[data_cnt++] = byte;
                if (data_cnt >= data_len) state = 4;
                break;

            case 4: // 帧尾: 0xFF
                if (byte == 0xFF)
                {
                    uint8_t valid_frame = 0U;

                    switch (func_code)
                    {
                        case 0x01: // 底盘使能 (仅接受0或1, 过滤错位伪帧)
                            if (raw_payload[0] <= 1U)
                            {
                                g_chassis_enable = raw_payload[0];
                                valid_frame = 1U;
                            }
                            break;
                        case 0x02: // 底盘速度 (上位机固定填第25字节为0x00, 顺带校验)
                        {
                            double vx, vy, wz;
                            memcpy(&vx, &raw_payload[0],  8);
                            memcpy(&vy, &raw_payload[8],  8);
                            memcpy(&wz, &raw_payload[16], 8);
                            if (raw_payload[24] == 0x00U && isfinite(vx) && isfinite(vy) && isfinite(wz))
                            {
                                g_cmd_vx = vx;
                                g_cmd_vy = vy;
                                g_cmd_wz = wz;
                                g_speed_updated = 1U;
                                valid_frame = 1U;
                            }
                            else
                            {
                                g_comm_bad_float_cnt++;
                            }
                            break;
                        }
                        case 0x03: // Arm使能
                            if (raw_payload[0] <= 1U)
                            {
                                g_arm_enable = raw_payload[0];
                                valid_frame = 1U;
                            }
                            break;
                        case 0x04: // Pump使能
                            if (raw_payload[0] <= 1U)
                            {
                                g_pump_enable = raw_payload[0];
                                valid_frame = 1U;
                            }
                            break;
                        case 0x05: // Arm角度
                        {
                            float yaw, roll, yaw_v, roll_v;
                            memcpy(&yaw,    &raw_payload[0],  4);
                            memcpy(&roll,   &raw_payload[4],  4);
                            memcpy(&yaw_v,  &raw_payload[8],  4);
                            memcpy(&roll_v, &raw_payload[12], 4);
                            if (isfinite(yaw) && isfinite(roll) && isfinite(yaw_v) && isfinite(roll_v))
                            {
                                g_arm_yaw    = yaw;
                                g_arm_roll   = roll;
                                g_arm_yaw_v  = yaw_v;
                                g_arm_roll_v = roll_v;
                                g_arm_updated = 1U;
                                valid_frame = 1U;
                            }
                            else
                            {
                                g_comm_bad_float_cnt++;
                            }
                            break;
                        }
                        case 0x06: // Pump速度
                        {
                            float pump_spd;
                            memcpy(&pump_spd, &raw_payload[0], 4);
                            if (isfinite(pump_spd))
                            {
                                g_pump_speed = pump_spd;
                                g_pump_updated = 1U;
                                valid_frame = 1U;
                            }
                            else
                            {
                                g_comm_bad_float_cnt++;
                            }
                            break;
                        }
                        case 0x07: // 预留: 清除指定电机故障(非0掩码生效)
                        {
                            uint8_t mask = raw_payload[0];
                            if (mask != 0U)
                            {
                                uint8_t xlc_mask = (uint8_t)(mask & 0x1FU);
                                uint8_t dm_mask  = (uint8_t)((mask >> 5) & 0x03U);
                                if (xlc_mask != 0U) Chassis_ClearFaultMask(xlc_mask);
                                if (dm_mask  != 0U) Arm_ClearFaultMask(dm_mask);
                                valid_frame = 1U;
                            }
                            break;
                        }
                        default:
                            break;
                    }

                    if (valid_frame)
                    {
                        comm_has_received = 1U;
                        comm_last_rx_tick = HAL_GetTick();
                        g_comm_timeout = 0U;
                    }
                }
                data_cnt = 0;
                state = 0;
                break;

            default:
                state = 0;
                break;
        }
    }
}


/* USER CODE BEGIN Header_FunTest_Entry */
/**
* @brief Function implementing the FunTest thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_FunTest_Entry */
void FunTest_Entry(void const * argument)
{
    /* USER CODE BEGIN FunTest_Entry */
    can_bsp_init();

    /* XLC伺服驱动器上电初始化需1~3s, 等待其就绪后再进行SDO配置 */
    osDelay(2000);

    Chassis_Init();
    Pump_Init();
    Arm_Init();

    /* 初始化全部就绪后开放USB接收队列, 避免开机2.3s期间积压截断旧帧 */
    comm_rx_head = 0U;
    comm_rx_tail = 0U;
    __DMB();
    comm_rx_ready = 1U;

    uint8_t busoff_div = 0U;
    for(;;)
    {
        Comm_ProcessRxRing();
        Comm_CheckTimeout();

        Chassis_Control();
        Pump_Control();
        Arm_Control();
        Comm_ReportMotorStatus();

        /* 每50ms巡检一次FDCAN1/2是否进入Bus-Off, 触发时自动恢复 */
        if (++busoff_div >= 25U)
        {
            busoff_div = 0U;
            can_bsp_check_busoff();
        }

        osDelay(2);  
    }
    /* USER CODE END FunTest_Entry */
}




void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart == &huart1)
    {
        if (memcmp(u1Rx, "test\n", U1_RX_LEN) == 0) u1RxFlag = 1;
        HAL_UART_Receive_IT(&huart1, u1Rx, U1_RX_LEN);
    }
    else if (huart == &huart7)
    {
        if (memcmp(u7Rx, "test\n", U7_RX_LEN) == 0) u7RxFlag = 1;
        HAL_UART_Receive_IT(&huart7, u7Rx, U7_RX_LEN);
    }
    else if (huart == &huart10)
    {
        if (memcmp(u10Rx, "test\n", U10_RX_LEN) == 0) u10RxFlag = 1;
        HAL_UART_Receive_IT(&huart10, u10Rx, U10_RX_LEN);
    }
}
