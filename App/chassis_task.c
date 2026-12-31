#include "chassis_task.h"
#include "fun_test_task.h"
#include "main.h"
#include "fdcan.h"
#include "can_bsp.h"
#include "xlc_motor.h"
#include "cmsis_os.h"
#include <math.h>
#include <string.h>

/* === 底盘与水泵物理参数及安全限幅 === */
#define CHASSIS_WHEEL_RADIUS_M    0.152                  // 轮子半径 152 mm
#define CHASSIS_GEAR_RATIO        5.0                    // 减速比 1:5
#define CHASSIS_HALF_SPAN_M       (0.75 / 2.0 + 0.75 / 2.0)
#define CHASSIS_PI                3.141592653589793

#define CHASSIS_VX_MAX_MPS        2.5                    // m/s (上位机限幅±2.0, 留安全余量)
#define CHASSIS_VY_MAX_MPS        2.5                    // m/s (上位机限幅±1.8, 留安全余量)
#define CHASSIS_WZ_MAX_RADPS      2.5                    // rad/s (上位机限幅±1.8, 留安全余量)
#define CHASSIS_MOTOR_MAX_DEGPS   18000.0                // deg/s (3000 rpm)
#define PUMP_MOTOR_MAX_DEGPS      18000.0                // deg/s (3000 rpm)

#define CHASSIS_ACCEL_DEGPS2      7500.0
#define CHASSIS_DECEL_DEGPS2      7500.0
#define PUMP_ACCEL_DEGPS2         5000.0
#define PUMP_DECEL_DEGPS2         5000.0

/* RPDO周期刷新分频(基于2ms主循环: 5->10ms=100Hz, 10->20ms=50Hz; 收到新指令时立即发送) */
#define CHASSIS_RPDO_DIV          5U
#define PUMP_RPDO_DIV             10U

/* XLC 在线监测、晚通电探测与报警SDO兜底读取周期 */
#define XLC_OFFLINE_TIMEOUT_MS    500U   // 25倍TPDO周期(20ms), 超过500ms无CAN反馈判掉线
#define XLC_ERR_SDO_POLL_MS       200U   // 仅当某电机出现Fault/Warning/EMCY时, 每200ms补读603Fh/1001h/1003h
#define XLC_OFFLINE_PROBE_MS      2000U  // 掉线电机每2s发1帧6041h探测, 捕获晚通电/丢Boot-up的驱动器
#define XLC_NO_TPDO_REINIT_MS     400U   // 收到SDO响应但超过400ms仍无TPDO2则自动补配PDO

/* === 全局变量 === */
uint8_t g_chassis_enable = 0;
double  g_cmd_vx = 0.0;
double  g_cmd_vy = 0.0;
double  g_cmd_wz = 0.0;
uint8_t g_speed_updated = 0;

uint8_t g_pump_enable = 0;
float   g_pump_speed  = 0.0f;
uint8_t g_pump_updated = 0;

volatile uint8_t g_chassis_fault = 0;
volatile uint8_t g_pump_fault    = 0;

/* XLC电机实例(全局可见, 方便Keil Watch直接查看status/actual/rx_cnt) */
XLC_Motor_t xlc_motor_1;
XLC_Motor_t xlc_motor_2;
XLC_Motor_t xlc_motor_3;
XLC_Motor_t xlc_motor_4;
XLC_Motor_t xlc_pump;

/* 底盘轮速 */
static double motor_1_speed = 0;
static double motor_2_speed = 0;
static double motor_3_speed = 0;
static double motor_4_speed = 0;

/* 底盘使能边沿检测与发帧节拍 */
static uint8_t chassis_able_prev  = 0;
static uint8_t chassis_fault_prev = 0;
static uint8_t pump_was_enabled   = 0;
static uint8_t pump_fault_prev    = 0;
static uint8_t chassis_tx_div     = 0;
static uint8_t pump_tx_div        = 0;
static uint8_t xlc_clear_req_mask = 0;

/* 5台XLC在线/掉线监控与故障SDO轮询状态(0..3底盘, 4水泵) */
static uint32_t xlc_prev_rx_cnt[XLC_MOTOR_COUNT]       = {0};
static uint32_t xlc_last_rx_tick[XLC_MOTOR_COUNT]      = {0};
uint8_t         xlc_online[XLC_MOTOR_COUNT]            = {0};
uint8_t         xlc_seen_online[XLC_MOTOR_COUNT]       = {0};
static uint32_t xlc_err_poll_tick[XLC_MOTOR_COUNT]     = {0};
static uint8_t  xlc_err_poll_step[XLC_MOTOR_COUNT]     = {0};
static uint32_t xlc_offline_probe_tick[XLC_MOTOR_COUNT]= {0};
static uint32_t xlc_no_tpdo_tick[XLC_MOTOR_COUNT]      = {0};


/* ===== CAN发送与延时适配(FDCAN1) ===== */
static void XLC_CAN_Transmit(uint32_t cob_id, const uint8_t *data, uint8_t dlc)
{
    fdcanx_send_data(&hfdcan1, cob_id, (uint8_t *)data, dlc);
}

static void OS_Delay(uint32_t ms) { osDelay(ms); }

static double clamp_d(double v, double lo, double hi)
{
    if (!isfinite(v)) return 0.0;
    if (v > hi) return hi;
    if (v < lo) return lo;
    return v;
}

static void XLC_ReinitMotor(XLC_Motor_t *motor, double accel, double decel)
{
    System_IWDG_Feed();
    motor->need_reinit           = 0U;
    motor->PDO_lock              = 0U;
    motor->tpdo2_rx_cnt          = 0U;
    motor->status.fault          = false;
    motor->status.emcy_code      = 0U;
    motor->status.error_code     = 0U;
    motor->status.error_register = 0U;
    osDelay(5); XLC_Motor_OpMode(motor); osDelay(5);
    XLC_Motor_SetMode(motor, XLC_MODE_VELOCITY); osDelay(5);
    XLC_Motor_ConfigRPDO(motor, accel, decel); osDelay(5);
    System_IWDG_Feed();
}

static XLC_Motor_t *XLC_GetMotorByIndex(uint8_t index)
{
    switch (index)
    {
        case 0U: return &xlc_motor_1;
        case 1U: return &xlc_motor_2;
        case 2U: return &xlc_motor_3;
        case 3U: return &xlc_motor_4;
        case 4U: return &xlc_pump;
        default: return NULL;
    }
}

/* 更新单台XLC在线状态, 晚通电探测补配PDO, 并在故障/警告时低频SDO补读603Fh/1001h/1003h:01 */
static void XLC_UpdateMotorDiag(uint8_t idx, XLC_Motor_t *motor)
{
    uint32_t now = HAL_GetTick();
    uint32_t cur = motor->rx_cnt;

    if (cur != xlc_prev_rx_cnt[idx])
    {
        xlc_prev_rx_cnt[idx]        = cur;
        xlc_last_rx_tick[idx]       = now;
        xlc_online[idx]             = 1U;
        xlc_seen_online[idx]        = 1U;
        xlc_offline_probe_tick[idx] = now;
    }
    else if (xlc_online[idx] && (uint32_t)(now - xlc_last_rx_tick[idx]) >= XLC_OFFLINE_TIMEOUT_MS)
    {
        xlc_online[idx]      = 0U;
        xlc_no_tpdo_tick[idx]= 0U;
    }

    if (!xlc_online[idx])
    {
        /* 对离线电机错峰低频(2s)SDO探测6041h, 捕获晚通电或漏掉Boot-up帧的驱动器 */
        if (xlc_offline_probe_tick[idx] == 0U)
        {
            xlc_offline_probe_tick[idx] = (uint32_t)(now + (uint32_t)idx * 200U);
            if (xlc_offline_probe_tick[idx] == 0U) xlc_offline_probe_tick[idx] = 1U;
        }
        else if ((int32_t)(now - xlc_offline_probe_tick[idx]) >= (int32_t)XLC_OFFLINE_PROBE_MS)
        {
            xlc_offline_probe_tick[idx] = (now == 0U) ? 1U : now;
            XLC_Motor_RequestSdoRead(motor, 0x6041U, 0U);
        }
        xlc_err_poll_tick[idx] = 0U;
        xlc_err_poll_step[idx] = 0U;
        return;
    }

    /* 若已收到SDO/NMT回复但一直无TPDO2(晚通电未配置PDO), 自动触发重配 */
    if (motor->tpdo2_rx_cnt > 0U)
    {
        xlc_no_tpdo_tick[idx] = 0U;
    }
    else
    {
        if (xlc_no_tpdo_tick[idx] == 0U)
        {
            xlc_no_tpdo_tick[idx] = (now == 0U) ? 1U : now;
        }
        else if ((uint32_t)(now - xlc_no_tpdo_tick[idx]) >= XLC_NO_TPDO_REINIT_MS)
        {
            xlc_no_tpdo_tick[idx] = (now == 0U) ? 1U : now;
            motor->need_reinit = 1U;
        }
    }

    if (motor->status.fault || motor->status.warning || motor->status.emcy_code != 0U)
    {
        if (xlc_err_poll_tick[idx] == 0U || (uint32_t)(now - xlc_err_poll_tick[idx]) >= XLC_ERR_SDO_POLL_MS)
        {
            xlc_err_poll_tick[idx] = (now == 0U) ? 1U : now;
            switch (xlc_err_poll_step[idx])
            {
                case 0U:
                    XLC_Motor_RequestSdoRead(motor, 0x603FU, 0U);
                    break;
                case 1U:
                    XLC_Motor_RequestSdoRead(motor, 0x1001U, 0U);
                    break;
                default:
                    XLC_Motor_RequestSdoRead(motor, 0x1003U, 1U);
                    break;
            }
            xlc_err_poll_step[idx] = (uint8_t)((xlc_err_poll_step[idx] + 1U) % 3U);
        }
    }
    else
    {
        xlc_err_poll_tick[idx] = 0U;
        xlc_err_poll_step[idx] = 0U;
    }
}

void Chassis_ClearFaultMask(uint8_t xlc_mask)
{
    xlc_clear_req_mask |= (uint8_t)(xlc_mask & 0x1FU);
}

void Chassis_GetMotorHealth(uint8_t index, XLC_Health_t *out)
{
    if (out == NULL) return;
    XLC_Motor_t *m = XLC_GetMotorByIndex(index);
    if (m == NULL)
    {
        memset(out, 0, sizeof(*out));
        return;
    }

    uint8_t online = xlc_online[index];
    out->online         = online;
    out->op_enabled     = (online && m->status.operation_enabled) ? 1U : 0U;
    out->fault          = (online && (m->status.fault || m->status.emcy_code != 0U)) ? 1U : 0U;
    out->warning        = (online && m->status.warning) ? 1U : 0U;
    out->emcy_active    = (online && m->status.emcy_code != 0U) ? 1U : 0U;
    out->sdo_abort      = (m->status.sdo_abort_cnt > 0U) ? 1U : 0U;
    out->nmt_state      = m->status.nmt_state;
    out->error_register = m->status.error_register;
    out->error_code     = m->status.error_code;
    out->emcy_code      = m->status.emcy_code;
    out->status_word    = m->status.status_word;
}


/* ===== 底盘运动学 ===== */
static void Move_Transfrom(double Vx, double Vy, double Vz)
{
    Vx = clamp_d(Vx, -CHASSIS_VX_MAX_MPS,   CHASSIS_VX_MAX_MPS);
    Vy = clamp_d(Vy, -CHASSIS_VY_MAX_MPS,   CHASSIS_VY_MAX_MPS);
    Vz = clamp_d(Vz, -CHASSIS_WZ_MAX_RADPS, CHASSIS_WZ_MAX_RADPS);

    motor_1_speed =   Vx - Vy - Vz * CHASSIS_HALF_SPAN_M;
    motor_2_speed =   Vx + Vy - Vz * CHASSIS_HALF_SPAN_M;
    motor_3_speed = -(Vx - Vy + Vz * CHASSIS_HALF_SPAN_M);
    motor_4_speed = -(Vx + Vy + Vz * CHASSIS_HALF_SPAN_M);

    const double scale = (CHASSIS_GEAR_RATIO * 180.0) / (CHASSIS_WHEEL_RADIUS_M * CHASSIS_PI);
    motor_1_speed = clamp_d(motor_1_speed * scale, -CHASSIS_MOTOR_MAX_DEGPS, CHASSIS_MOTOR_MAX_DEGPS);
    motor_2_speed = clamp_d(motor_2_speed * scale, -CHASSIS_MOTOR_MAX_DEGPS, CHASSIS_MOTOR_MAX_DEGPS);
    motor_3_speed = clamp_d(motor_3_speed * scale, -CHASSIS_MOTOR_MAX_DEGPS, CHASSIS_MOTOR_MAX_DEGPS);
    motor_4_speed = clamp_d(motor_4_speed * scale, -CHASSIS_MOTOR_MAX_DEGPS, CHASSIS_MOTOR_MAX_DEGPS);
}


/* ===== 初始化 ===== */
void Chassis_PreInit(void)
{
    XLC_Motor_Init(&xlc_motor_1, 1, XLC_MODE_VELOCITY, XLC_CAN_Transmit, OS_Delay);
    XLC_Motor_Init(&xlc_motor_2, 2, XLC_MODE_VELOCITY, XLC_CAN_Transmit, OS_Delay);
    XLC_Motor_Init(&xlc_motor_3, 3, XLC_MODE_VELOCITY, XLC_CAN_Transmit, OS_Delay);
    XLC_Motor_Init(&xlc_motor_4, 4, XLC_MODE_VELOCITY, XLC_CAN_Transmit, OS_Delay);
}

void Chassis_Init(void)
{
    if (xlc_motor_1.can_id == 0U) Chassis_PreInit();
    XLC_ReinitMotor(&xlc_motor_1, CHASSIS_ACCEL_DEGPS2, CHASSIS_DECEL_DEGPS2);
    XLC_ReinitMotor(&xlc_motor_2, CHASSIS_ACCEL_DEGPS2, CHASSIS_DECEL_DEGPS2);
    XLC_ReinitMotor(&xlc_motor_3, CHASSIS_ACCEL_DEGPS2, CHASSIS_DECEL_DEGPS2);
    XLC_ReinitMotor(&xlc_motor_4, CHASSIS_ACCEL_DEGPS2, CHASSIS_DECEL_DEGPS2);
}

void Pump_PreInit(void)
{
    XLC_Motor_Init(&xlc_pump, 6, XLC_MODE_VELOCITY, XLC_CAN_Transmit, OS_Delay);
}

void Pump_Init(void)
{
    if (xlc_pump.can_id == 0U) Pump_PreInit();
    XLC_ReinitMotor(&xlc_pump, PUMP_ACCEL_DEGPS2, PUMP_DECEL_DEGPS2);
}

void Chassis_EmergencyStop(void)
{
    g_cmd_vx = 0.0;
    g_cmd_vy = 0.0;
    g_cmd_wz = 0.0;
    g_speed_updated  = 0U;
    g_chassis_enable = 0U;
    chassis_able_prev = 0U;
    chassis_tx_div    = 0U;

    XLC_Motor_SendSpeedRPDO(&xlc_motor_1, 0.0);
    XLC_Motor_SendSpeedRPDO(&xlc_motor_2, 0.0);
    XLC_Motor_SendSpeedRPDO(&xlc_motor_3, 0.0);
    XLC_Motor_SendSpeedRPDO(&xlc_motor_4, 0.0);
    XLC_Motor_Disable(&xlc_motor_1);
    XLC_Motor_Disable(&xlc_motor_2);
    XLC_Motor_Disable(&xlc_motor_3);
    XLC_Motor_Disable(&xlc_motor_4);
}

void Pump_EmergencyStop(void)
{
    g_pump_speed     = 0.0f;
    g_pump_updated   = 0U;
    g_pump_enable    = 0U;
    pump_was_enabled = 0U;
    pump_tx_div      = 0U;

    XLC_Motor_SendSpeedRPDO(&xlc_pump, 0.0);
    XLC_Motor_Disable(&xlc_pump);
}


/* 并行使能4台底盘伺服: 阻塞耗时由80ms降至20ms, 含Fault自动清错 */
static void Chassis_EnableAll(void)
{
    uint8_t any_fault = 0U;
    if (xlc_motor_1.status.fault) { XLC_Motor_FaultReset(&xlc_motor_1); any_fault = 1U; }
    if (xlc_motor_2.status.fault) { XLC_Motor_FaultReset(&xlc_motor_2); any_fault = 1U; }
    if (xlc_motor_3.status.fault) { XLC_Motor_FaultReset(&xlc_motor_3); any_fault = 1U; }
    if (xlc_motor_4.status.fault) { XLC_Motor_FaultReset(&xlc_motor_4); any_fault = 1U; }
    if (any_fault) { osDelay(10); }

    XLC_Motor_CommandWord(&xlc_motor_1, 6);
    XLC_Motor_CommandWord(&xlc_motor_2, 6);
    XLC_Motor_CommandWord(&xlc_motor_3, 6);
    XLC_Motor_CommandWord(&xlc_motor_4, 6);
    osDelay(10);

    XLC_Motor_CommandWord(&xlc_motor_1, 7);
    XLC_Motor_CommandWord(&xlc_motor_2, 7);
    XLC_Motor_CommandWord(&xlc_motor_3, 7);
    XLC_Motor_CommandWord(&xlc_motor_4, 7);
    osDelay(10);

    XLC_Motor_CommandWord(&xlc_motor_1, 15);
    XLC_Motor_CommandWord(&xlc_motor_2, 15);
    XLC_Motor_CommandWord(&xlc_motor_3, 15);
    XLC_Motor_CommandWord(&xlc_motor_4, 15);
}

/* ===== 每周期调用 ===== */
void Chassis_Control(void)
{
    /* 更新4台底盘伺服在线状态并在故障/警告时自动SDO补读故障码 */
    XLC_UpdateMotorDiag(0U, &xlc_motor_1);
    XLC_UpdateMotorDiag(1U, &xlc_motor_2);
    XLC_UpdateMotorDiag(2U, &xlc_motor_3);
    XLC_UpdateMotorDiag(3U, &xlc_motor_4);

    /* 处理上位机0x07清错请求(bit0..3对应底盘1..4; 清错后同步清零旧速度并重走6->7->15使能) */
    if ((xlc_clear_req_mask & 0x0FU) != 0U)
    {
        if (xlc_clear_req_mask & 0x01U) XLC_Motor_FaultReset(&xlc_motor_1);
        if (xlc_clear_req_mask & 0x02U) XLC_Motor_FaultReset(&xlc_motor_2);
        if (xlc_clear_req_mask & 0x04U) XLC_Motor_FaultReset(&xlc_motor_3);
        if (xlc_clear_req_mask & 0x08U) XLC_Motor_FaultReset(&xlc_motor_4);
        xlc_clear_req_mask &= (uint8_t)(~0x0FU);
        g_cmd_vx = 0.0;
        g_cmd_vy = 0.0;
        g_cmd_wz = 0.0;
        osDelay(10);
        chassis_able_prev = 0U;
    }

    /* 若某台底盘伺服拍急停/断电重启(收到0x700+ID上线帧或晚通电补配), 先停其余轮再自动重配PDO */
    if (xlc_motor_1.need_reinit || xlc_motor_2.need_reinit ||
        xlc_motor_3.need_reinit || xlc_motor_4.need_reinit)
    {
        if (chassis_able_prev)
        {
            XLC_Motor_SendSpeedRPDO(&xlc_motor_1, 0.0);
            XLC_Motor_SendSpeedRPDO(&xlc_motor_2, 0.0);
            XLC_Motor_SendSpeedRPDO(&xlc_motor_3, 0.0);
            XLC_Motor_SendSpeedRPDO(&xlc_motor_4, 0.0);
        }
        if (xlc_motor_1.need_reinit) { XLC_ReinitMotor(&xlc_motor_1, CHASSIS_ACCEL_DEGPS2, CHASSIS_DECEL_DEGPS2); }
        if (xlc_motor_2.need_reinit) { XLC_ReinitMotor(&xlc_motor_2, CHASSIS_ACCEL_DEGPS2, CHASSIS_DECEL_DEGPS2); }
        if (xlc_motor_3.need_reinit) { XLC_ReinitMotor(&xlc_motor_3, CHASSIS_ACCEL_DEGPS2, CHASSIS_DECEL_DEGPS2); }
        if (xlc_motor_4.need_reinit) { XLC_ReinitMotor(&xlc_motor_4, CHASSIS_ACCEL_DEGPS2, CHASSIS_DECEL_DEGPS2); }
        chassis_able_prev = 0U;
    }

    /* 实时检查4轮Fault/EMCY及运行中突然掉线(曾上线但现在掉线): 任一轮异常立即全底盘联动停车 */
    uint8_t wheel_dropped = ((xlc_seen_online[0] && !xlc_online[0]) ||
                             (xlc_seen_online[1] && !xlc_online[1]) ||
                             (xlc_seen_online[2] && !xlc_online[2]) ||
                             (xlc_seen_online[3] && !xlc_online[3])) ? 1U : 0U;
    uint8_t fault_now = ((xlc_motor_1.status.fault || xlc_motor_1.status.emcy_code != 0U) ||
                         (xlc_motor_2.status.fault || xlc_motor_2.status.emcy_code != 0U) ||
                         (xlc_motor_3.status.fault || xlc_motor_3.status.emcy_code != 0U) ||
                         (xlc_motor_4.status.fault || xlc_motor_4.status.emcy_code != 0U) ||
                         wheel_dropped) ? 1U : 0U;
    g_chassis_fault = fault_now;

    if (g_chassis_enable)
    {
        uint8_t send_now = 0U;

        if (!chassis_able_prev)
        {
            Chassis_EnableAll();
            chassis_tx_div = 0U;
            send_now = 1U;
        }

        if (fault_now && !chassis_fault_prev)
        {
            /* 故障上升沿清零残留速度指令, 防止故障恢复后按旧速度突冲 */
            g_cmd_vx = 0.0;
            g_cmd_vy = 0.0;
            g_cmd_wz = 0.0;
            send_now = 1U;
        }
        chassis_fault_prev = fault_now;

        if (g_speed_updated)
        {
            g_speed_updated = 0U;
            send_now = 1U;
        }
        if (++chassis_tx_div >= CHASSIS_RPDO_DIV)
        {
            chassis_tx_div = 0U;
            send_now = 1U;
        }

        if (g_chassis_fault)
        {
            if (send_now)
            {
                XLC_Motor_SendSpeedRPDO(&xlc_motor_1, 0.0);
                XLC_Motor_SendSpeedRPDO(&xlc_motor_2, 0.0);
                XLC_Motor_SendSpeedRPDO(&xlc_motor_3, 0.0);
                XLC_Motor_SendSpeedRPDO(&xlc_motor_4, 0.0);
            }
        }
        else if (send_now)
        {
            Move_Transfrom(g_cmd_vx, g_cmd_vy, g_cmd_wz);
            XLC_Motor_SendSpeedRPDO(&xlc_motor_1, motor_1_speed);
            XLC_Motor_SendSpeedRPDO(&xlc_motor_2, motor_2_speed);
            XLC_Motor_SendSpeedRPDO(&xlc_motor_3, motor_3_speed);
            XLC_Motor_SendSpeedRPDO(&xlc_motor_4, motor_4_speed);
        }
    }
    else
    {
        chassis_fault_prev = fault_now;

        /* 下降沿仅执行一次停车与失能, 并清零残留速度防止下次使能突冲 */
        if (chassis_able_prev)
        {
            g_cmd_vx = 0.0;
            g_cmd_vy = 0.0;
            g_cmd_wz = 0.0;
            XLC_Motor_SendSpeedRPDO(&xlc_motor_1, 0.0);
            XLC_Motor_SendSpeedRPDO(&xlc_motor_2, 0.0);
            XLC_Motor_SendSpeedRPDO(&xlc_motor_3, 0.0);
            XLC_Motor_SendSpeedRPDO(&xlc_motor_4, 0.0);

            XLC_Motor_Disable(&xlc_motor_1);
            XLC_Motor_Disable(&xlc_motor_2);
            XLC_Motor_Disable(&xlc_motor_3);
            XLC_Motor_Disable(&xlc_motor_4);
        }
        chassis_tx_div = 0U;
    }
    chassis_able_prev = g_chassis_enable;
}

void Pump_Control(void)
{
    XLC_UpdateMotorDiag(4U, &xlc_pump);

    if ((xlc_clear_req_mask & 0x10U) != 0U)
    {
        XLC_Motor_FaultReset(&xlc_pump);
        xlc_clear_req_mask &= (uint8_t)(~0x10U);
        g_pump_speed = 0.0f;
        osDelay(10);
        pump_was_enabled = 0U;
    }

    if (xlc_pump.need_reinit)
    {
        XLC_ReinitMotor(&xlc_pump, PUMP_ACCEL_DEGPS2, PUMP_DECEL_DEGPS2);
        pump_was_enabled = 0U;
    }

    uint8_t p_fault = (xlc_pump.status.fault || xlc_pump.status.emcy_code != 0U ||
                       (xlc_seen_online[4] && !xlc_online[4])) ? 1U : 0U;
    g_pump_fault = p_fault;

    if (g_pump_enable)
    {
        uint8_t send_now = 0U;

        if (!pump_was_enabled)
        {
            XLC_Motor_Enable(&xlc_pump);
            pump_tx_div = 0U;
            send_now = 1U;
        }

        if (p_fault && !pump_fault_prev)
        {
            g_pump_speed = 0.0f;
            send_now = 1U;
        }
        pump_fault_prev = p_fault;

        if (g_pump_updated)
        {
            g_pump_updated = 0U;
            send_now = 1U;
        }
        if (++pump_tx_div >= PUMP_RPDO_DIV)
        {
            pump_tx_div = 0U;
            send_now = 1U;
        }

        if (send_now)
        {
            double spd = g_pump_fault ? 0.0 : clamp_d((double)g_pump_speed, -PUMP_MOTOR_MAX_DEGPS, PUMP_MOTOR_MAX_DEGPS);
            XLC_Motor_SendSpeedRPDO(&xlc_pump, spd);
        }
    }
    else
    {
        pump_fault_prev = p_fault;

        if (pump_was_enabled)
        {
            XLC_Motor_SendSpeedRPDO(&xlc_pump, 0.0);
            XLC_Motor_Disable(&xlc_pump);
            /* 关泵下降沿清零目标转速, 防止下次一使能即带上次残留转速启动 */
            g_pump_speed = 0.0f;
        }
        pump_tx_div = 0U;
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

