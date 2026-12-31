#include "fun_test_task.h"
#include "arm_task.h"
#include "chassis_task.h"
#include "key_task.h"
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

/* === USB 上行电机运动状态与电压遥测帧(FuncCode=0x82, 固定58字节, 10Hz单USB包直发) === */
#define COMM_TX_FUNC_MOTION     0x82U
#define COMM_TX_MOTION_PAYLOAD  52U
#define COMM_TX_MOTION_LEN      58U   // 2B头 + 1B功能码 + 1B长度 + 52B载荷 + 1B CRC8 + 1B尾
#define COMM_TX_MOTION_PERIOD   100U  // 稳态周期 10Hz

static uint8_t           comm_rx_ring[COMM_RX_RING_SIZE];
static volatile uint16_t comm_rx_head  = 0U;
static volatile uint16_t comm_rx_tail  = 0U;
static volatile uint8_t  comm_rx_ready = 0U;  // 电机初始化完成后才开放入队, 避免上电2.3s内缓冲溢出

volatile uint8_t  g_comm_timeout         = 0U;
volatile uint32_t g_comm_rx_overflow_cnt = 0U;
volatile uint32_t g_comm_bad_float_cnt   = 0U;
volatile uint32_t g_comm_tx_cnt          = 0U;
volatile uint32_t g_comm_tx_busy_cnt     = 0U;
volatile uint32_t g_comm_tx_motion_cnt   = 0U;
volatile uint8_t  g_last_reset_iwdg      = 0U;
uint8_t           g_comm_tx_last_frame[COMM_TX_FRAME_LEN];
uint8_t           g_comm_tx_last_motion[COMM_TX_MOTION_LEN];

static uint8_t  comm_has_received = 0U;
static uint32_t comm_last_rx_tick = 0U;

static uint8_t  comm_tx_seq        = 0U;
static uint8_t  comm_tx_has_sent   = 0U;
static uint32_t comm_last_tx_tick  = 0U;
static uint8_t  comm_last_tx_sig[39];

static uint8_t  comm_motion_seq    = 0U;
static uint32_t comm_last_mot_tick = 0U;

/* 硬件独立看门狗(IWDG1): 超时~1000ms, Keil调试暂停时自动冻结 */
static void System_IWDG_Init(void)
{
    g_last_reset_iwdg = ((RCC->RSR & RCC_RSR_IWDG1RSTF) != 0U) ? 1U : 0U;
    SET_BIT(RCC->RSR, RCC_RSR_RMVF);

    /* Keil Debug 断点暂停时冻结 IWDG1, 避免调试时被看门狗复位 */
    SET_BIT(DBGMCU->APB4FZ1, DBGMCU_APB4FZ1_DBG_IWDG1);

    /* 确保 LSI (32kHz) 启动就绪 */
    SET_BIT(RCC->CSR, RCC_CSR_LSION);
    uint32_t t0 = HAL_GetTick();
    while ((RCC->CSR & RCC_CSR_LSIRDY) == 0U)
    {
        if ((uint32_t)(HAL_GetTick() - t0) >= 50U) break;
    }

    IWDG1->KR  = 0x0000CCCCUL; /* 启动 IWDG1 */
    IWDG1->KR  = 0x00005555UL; /* 解锁 PR/RLR 写入 */
    IWDG1->PR  = 0x00000003UL; /* 分频 /32 -> 1kHz (32kHz / 32) */
    IWDG1->RLR = 1000UL;       /* 1000 ticks ≈ 1000ms 超时 */

    t0 = HAL_GetTick();
    while ((IWDG1->SR & (IWDG_SR_PVU | IWDG_SR_RVU)) != 0U)
    {
        if ((uint32_t)(HAL_GetTick() - t0) >= 50U) break;
    }
    IWDG1->KR = 0x0000AAAAUL;  /* 首次喂狗 */
}

void System_IWDG_Feed(void)
{
    IWDG1->KR = 0x0000AAAAUL;
}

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
static uint8_t Comm_ReportMotorStatus(void)
{
    if (hUsbDeviceHS.dev_state != USBD_STATE_CONFIGURED) return 0U;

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
    if (g_can1_busoff_active)  sys_flags |= (1U << 4);
    if (g_can2_busoff_active)  sys_flags |= (1U << 5);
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
            return 1U;
        }
        else if (res == USBD_BUSY)
        {
            g_comm_tx_busy_cnt++;
            return 1U; /* USB忙时本拍跳过0x82, 避免同拍重复撞忙 */
        }
    }
    return 0U;
}

/**
 * @brief  打包并上报全部电机运动反馈与控制板电压(FuncCode=0x82, 固定58字节, 10Hz)
 *
 * 帧格式(58字节, 单64B USB包直发, 小端序):
 *   [0..1]   0xFF 0xEE       帧头
 *   [2]      0x82            功能码(运动反馈与电压遥测)
 *   [3]      52 (0x34)       Payload字节数
 *   [4]      seq             递增帧序号(0..255)
 *   [5]      flags           b0:vbus有效 b1:Pitch反馈有效 b2:Roll反馈有效 b3:上次为看门狗复位 b4:蜂鸣器静音
 *   [6..7]   vbus_mv         控制板供电电压(uint16 LE, 单位mV)
 *   [8..23]  wheel_vel[4]    底盘4轮实测速度(float32 LE, deg/s)
 *   [24..27] pump_vel        水泵实测速度(float32 LE, deg/s)
 *   [28..31] pump_torque     水泵实测转矩(float32 LE, Nm)
 *   [32..35] pitch_deg       机械臂Pitch实测角度(float32 LE, deg)
 *   [36..39] roll_deg        机械臂Roll实测角度(float32 LE, deg)
 *   [40..43] pitch_vel       机械臂Pitch实测速度(float32 LE, rad/s)
 *   [44..47] roll_vel        机械臂Roll实测速度(float32 LE, rad/s)
 *   [48..51] pitch_torque    机械臂Pitch实测力矩(float32 LE, Nm)
 *   [52..55] roll_torque     机械臂Roll实测力矩(float32 LE, Nm)
 *   [56]     CRC8            poly=0x07 init=0x00 覆盖[2..55]
 *   [57]     0xFF            帧尾
 */
static void Comm_ReportMotionTelemetry(void)
{
    if (!CDC_IsTxReady()) return;

    uint32_t now = HAL_GetTick();
    if ((uint32_t)(now - comm_last_mot_tick) < COMM_TX_MOTION_PERIOD) return;

    uint8_t frame[COMM_TX_MOTION_LEN];
    uint8_t flags = 0U;
    if (g_vbus_valid)            flags |= (1U << 0);
    if (dm_pitch.feedback_valid) flags |= (1U << 1);
    if (dm_roll.feedback_valid)  flags |= (1U << 2);
    if (g_last_reset_iwdg)       flags |= (1U << 3);
    if (g_buzzer_mute)           flags |= (1U << 4);

    uint16_t vbus_mv = 0U;
    if (g_vbus_valid && isfinite(vbus) && vbus > 0.0f)
    {
        float mv_f = vbus * 1000.0f;
        vbus_mv = (mv_f >= 65535.0f) ? 65535U : (uint16_t)mv_f;
    }

    float w1_vel   = (float)xlc_motor_1.actual.actual_velocity;
    float w2_vel   = (float)xlc_motor_2.actual.actual_velocity;
    float w3_vel   = (float)xlc_motor_3.actual.actual_velocity;
    float w4_vel   = (float)xlc_motor_4.actual.actual_velocity;
    float pump_vel = (float)xlc_pump.actual.actual_velocity;
    float pump_tq  = (float)xlc_pump.actual.actual_torque;
    float p_deg    = dm_pitch.feedback_pos * ARM_RAD2DEG;
    float r_deg    = dm_roll.feedback_pos  * ARM_RAD2DEG;
    float p_vel    = dm_pitch.feedback_vel;
    float r_vel    = dm_roll.feedback_vel;
    float p_tq     = dm_pitch.feedback_torque;
    float r_tq     = dm_roll.feedback_torque;

    frame[0] = 0xFFU;
    frame[1] = 0xEEU;
    frame[2] = COMM_TX_FUNC_MOTION;
    frame[3] = COMM_TX_MOTION_PAYLOAD;
    frame[4] = comm_motion_seq;
    frame[5] = flags;
    frame[6] = (uint8_t)(vbus_mv & 0xFFU);
    frame[7] = (uint8_t)((vbus_mv >> 8) & 0xFFU);

    memcpy(&frame[8],  &w1_vel,   4U);
    memcpy(&frame[12], &w2_vel,   4U);
    memcpy(&frame[16], &w3_vel,   4U);
    memcpy(&frame[20], &w4_vel,   4U);
    memcpy(&frame[24], &pump_vel, 4U);
    memcpy(&frame[28], &pump_tq,  4U);
    memcpy(&frame[32], &p_deg,    4U);
    memcpy(&frame[36], &r_deg,    4U);
    memcpy(&frame[40], &p_vel,    4U);
    memcpy(&frame[44], &r_vel,    4U);
    memcpy(&frame[48], &p_tq,     4U);
    memcpy(&frame[52], &r_tq,     4U);

    frame[56] = Comm_CalcCrc8(&frame[2], 54U);
    frame[57] = 0xFFU;
    memcpy(g_comm_tx_last_motion, frame, COMM_TX_MOTION_LEN);

    uint8_t res = CDC_Transmit_HS(frame, COMM_TX_MOTION_LEN);
    if (res == USBD_OK)
    {
        comm_motion_seq++;
        g_comm_tx_motion_cnt++;
        comm_last_mot_tick = now;
    }
    else if (res == USBD_BUSY)
    {
        g_comm_tx_busy_cnt++;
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
 *   FuncCode=0x08: N=1,  软件急停(1=安全急停:停底盘/泵且臂原地锁定; 2=全机断使能急停)
 *   FuncCode=0x09: N=1,  纯心跳帧(刷新通信看门狗, 便于仅测水泵/机械臂时防超时)
 *   FuncCode=0x0A: N=17, 机械臂解耦单轴/双轴控制(1B axis_mask + 4个float: pitch/roll/pitch_v/roll_v)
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
                else if (func_code == 0x08) { data_len = 1;  state = 3; }
                else if (func_code == 0x09) { data_len = 1;  state = 3; }
                else if (func_code == 0x0A) { data_len = 17; state = 3; }
                else if (byte == 0xFF)      { state = 1; }
                else                        { state = 0; }
                break;

            case 3: // 收集Payload
                if (data_cnt < 32) raw_payload[data_cnt++] = byte;
                if (data_cnt >= data_len) state = 4;
                break;

            case 4: // 帧尾: 0xFF
            {
                uint8_t valid_frame = 0U;
                if (byte == 0xFF)
                {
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
                        case 0x05: // Arm角度(兼容旧双轴协议)
                        {
                            float yaw, roll, yaw_v, roll_v;
                            memcpy(&yaw,    &raw_payload[0],  4);
                            memcpy(&roll,   &raw_payload[4],  4);
                            memcpy(&yaw_v,  &raw_payload[8],  4);
                            memcpy(&roll_v, &raw_payload[12], 4);
                            if (isfinite(yaw) && isfinite(roll) && isfinite(yaw_v) && isfinite(roll_v))
                            {
                                Arm_SetAxisTarget(0x03U, yaw, roll, yaw_v, roll_v);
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
                        case 0x08: // 软件急停: 1=安全急停(臂原地保持), 2=全机断使能
                            if (raw_payload[0] == 1U || raw_payload[0] == 2U)
                            {
                                Chassis_EmergencyStop();
                                Pump_EmergencyStop();
                                Arm_EmergencyStop((raw_payload[0] == 2U) ? 1U : 0U);
                                valid_frame = 1U;
                            }
                            break;
                        case 0x09: // 纯心跳帧: 刷新通信看门狗
                            valid_frame = 1U;
                            break;
                        case 0x0A: // 机械臂解耦单轴/双轴控制(axis_mask: bit0=Pitch, bit1=Roll)
                        {
                            uint8_t axis_mask = raw_payload[0];
                            float pitch_deg, roll_deg, pitch_v, roll_v;
                            memcpy(&pitch_deg, &raw_payload[1],  4);
                            memcpy(&roll_deg,  &raw_payload[5],  4);
                            memcpy(&pitch_v,   &raw_payload[9],  4);
                            memcpy(&roll_v,    &raw_payload[13], 4);
                            if (axis_mask != 0U && (axis_mask & (uint8_t)(~0x03U)) == 0U)
                            {
                                uint8_t ok = 1U;
                                if ((axis_mask & 0x01U) && (!isfinite(pitch_deg) || !isfinite(pitch_v))) ok = 0U;
                                if ((axis_mask & 0x02U) && (!isfinite(roll_deg)  || !isfinite(roll_v)))  ok = 0U;
                                if (ok)
                                {
                                    Arm_SetAxisTarget(axis_mask, pitch_deg, roll_deg, pitch_v, roll_v);
                                    valid_frame = 1U;
                                }
                                else
                                {
                                    g_comm_bad_float_cnt++;
                                }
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
                /* 若错位导致本帧非法而尾字节恰好是0xFF, 保留state=1立即对接下一帧帧头 */
                state = (!valid_frame && byte == 0xFFU) ? 1 : 0;
                break;
            }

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
    /* 先初始化全部电机句柄再开启CAN中断, 消除初始化竞态并捕获开机2s等待期内的Boot-up帧 */
    Chassis_PreInit();
    Pump_PreInit();
    Arm_PreInit();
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

    /* 初始化全部完成后再启动硬件看门狗(IWDG1 ~1000ms超时, 调试暂停自动冻结) */
    System_IWDG_Init();

    uint8_t busoff_div = 0U;
    for(;;)
    {
        System_IWDG_Feed();

        Comm_ProcessRxRing();
        Comm_CheckTimeout();

        Chassis_Control();
        Pump_Control();
        Arm_Control();

        /* 错峰发送0x81错误总报(5Hz+事件触发)与0x82运动遥测(10Hz), 避免同拍争用USB TX FIFO */
        if (!Comm_ReportMotorStatus())
        {
            Comm_ReportMotionTelemetry();
        }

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
