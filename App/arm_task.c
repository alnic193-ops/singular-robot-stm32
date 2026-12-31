#include "arm_task.h"
#include "main.h"
#include "fdcan.h"
#include "can_bsp.h"
#include "dm_motor.h"
#include "cmsis_os.h"
#include <math.h>

/* === 全局变量 === */
uint8_t g_arm_enable = 0;
float   g_arm_yaw    = 0.0f;
float   g_arm_roll   = 0.0f;
float   g_arm_yaw_v  = 0.0f;
float   g_arm_roll_v = 0.0f;
uint8_t g_arm_updated = 0;

/* 维护触发与故障标志: Watch窗口写1触发, 自动清零(设零与存Flash建议在失能状态下触发) */
uint8_t          g_arm_set_zero  = 0;
uint8_t          g_arm_save_zero = 0;
uint8_t          g_arm_clear_err = 0;
volatile uint8_t g_arm_fault     = 0;

/* DM电机实例(全局可见, 方便Keil Watch直接查看error/temp/feedback_pos/rx_cnt) */
DM_Motor_t dm_pitch;
DM_Motor_t dm_roll;

/* 使能边沿检测、CAN2错峰发帧、失能态状态问询与Flash写入保护 */
static uint8_t  arm_was_enabled    = 0;
static uint8_t  arm_tx_toggle      = 0;
static uint8_t  arm_idle_poll_div  = 0;
static uint8_t  arm_idle_poll_idx  = 0;
static uint8_t  arm_save_busy      = 0;
static uint32_t arm_save_tick      = 0;
static uint8_t  arm_clear_req_mask = 0;

/* 达妙电机在线/掉线监控(基于rx_cnt变化) */
static uint32_t dm_prev_rx_cnt[ARM_JOINT_COUNT]   = {0U, 0U};
static uint32_t dm_last_rx_tick[ARM_JOINT_COUNT]  = {0U, 0U};
uint8_t         dm_online[ARM_JOINT_COUNT]        = {0U, 0U};

#define ARM_FLASH_SAVE_GUARD_MS  40U    // 手册p.16-17: 存Flash耗时最大30ms, 留40ms保护窗口
#define ARM_IDLE_POLL_DIV        50U    // 失能态每100ms交替问询1台(单轴200ms=5Hz), 实时获取ERR/温度/在线状态
#define DM_OFFLINE_TIMEOUT_MS    1000U  // 超过1000ms未收到状态反馈判掉线(5倍失能问询周期)


/* FDCAN2发送(DM电机专用) */
static void DM_CAN_Transmit(uint32_t cob_id, const uint8_t *data, uint8_t dlc)
{
    fdcanx_send_data(&hfdcan2, cob_id, (uint8_t *)data, dlc);
}


void Arm_Init(void)
{
    DM_Motor_Init(&dm_pitch, 1, DM_CAN_Transmit);
    DM_Motor_Init(&dm_roll,  2, DM_CAN_Transmit);

    /* 上电自动读取两台电机真实 PMAX/VMAX/TMAX/CTRL_MODE, 避免不同型号映射范围失真 */
    DM_Motor_ReadParam(&dm_pitch, DM_RID_PMAX);      osDelay(2);
    DM_Motor_ReadParam(&dm_pitch, DM_RID_VMAX);      osDelay(2);
    DM_Motor_ReadParam(&dm_pitch, DM_RID_TMAX);      osDelay(2);
    DM_Motor_ReadParam(&dm_pitch, DM_RID_CTRL_MODE); osDelay(2);

    DM_Motor_ReadParam(&dm_roll,  DM_RID_PMAX);      osDelay(2);
    DM_Motor_ReadParam(&dm_roll,  DM_RID_VMAX);      osDelay(2);
    DM_Motor_ReadParam(&dm_roll,  DM_RID_TMAX);      osDelay(2);
    DM_Motor_ReadParam(&dm_roll,  DM_RID_CTRL_MODE); osDelay(2);

    /* 上电发一帧失能问询(0xFD), 立即刷新初始位置、错误码、温度与在线状态 */
    DM_Motor_Disable(&dm_pitch); osDelay(2);
    DM_Motor_Disable(&dm_roll);  osDelay(2);
}

static void Arm_UpdateOnlineState(void)
{
    uint32_t now = HAL_GetTick();
    DM_Motor_t *motors[ARM_JOINT_COUNT] = { &dm_pitch, &dm_roll };

    for (uint8_t i = 0U; i < ARM_JOINT_COUNT; i++)
    {
        uint32_t cur = motors[i]->rx_cnt;
        if (cur != dm_prev_rx_cnt[i])
        {
            dm_prev_rx_cnt[i]  = cur;
            dm_last_rx_tick[i] = now;
            dm_online[i]       = 1U;
        }
        else if (dm_online[i] && (uint32_t)(now - dm_last_rx_tick[i]) >= DM_OFFLINE_TIMEOUT_MS)
        {
            dm_online[i] = 0U;
        }
    }
}

void Arm_ClearFaultMask(uint8_t dm_mask)
{
    arm_clear_req_mask |= (uint8_t)(dm_mask & 0x03U);
}

void Arm_GetMotorHealth(uint8_t index, DM_Health_t *out)
{
    if (out == NULL || index >= ARM_JOINT_COUNT) return;
    DM_Motor_t *m = (index == 0U) ? &dm_pitch : &dm_roll;

    uint8_t err = m->error;
    out->online       = dm_online[index];
    out->enabled      = (out->online && err == DM_ERR_ENABLED) ? 1U : 0U;
    out->fault        = (out->online && DM_IS_FAULT(err)) ? 1U : 0U;
    out->param_synced = m->param_synced;
    out->error_code   = err;
    out->temp_mos     = m->temp_mos;
    out->temp_rotor   = m->temp_rotor;
}


void Arm_Control(void)
{
    Arm_UpdateOnlineState();

    /* 实时汇总机械臂电机故障状态(手册: 0失能,1使能, 0x2~0xE均为故障) */
    g_arm_fault = (DM_IS_FAULT(dm_pitch.error) || DM_IS_FAULT(dm_roll.error)) ? 1U : 0U;

    /* Flash写入保护窗口内(40ms)暂停发帧, 防止干扰电机片内Flash烧写 */
    if (arm_save_busy)
    {
        if ((uint32_t)(HAL_GetTick() - arm_save_tick) < ARM_FLASH_SAVE_GUARD_MS)
        {
            return;
        }
        arm_save_busy = 0U;
    }

    /* 维护命令独立于使能状态: 手册要求设零与存Flash在失能状态下执行 */
    if (g_arm_clear_err)
    {
        arm_clear_req_mask |= 0x03U;
        g_arm_clear_err = 0U;
    }
    if (arm_clear_req_mask != 0U)
    {
        if (arm_clear_req_mask & 0x01U) DM_Motor_ClearError(&dm_pitch);
        if (arm_clear_req_mask & 0x02U) DM_Motor_ClearError(&dm_roll);
        arm_clear_req_mask = 0U;
        /* 清错后电机已退出使能态: 清旧目标标志并复位使能边沿, 防止重使能时向故障前旧目标猛甩 */
        g_arm_updated   = 0U;
        arm_was_enabled = 0U;
        return;
    }
    if (g_arm_set_zero)
    {
        DM_Motor_SetZero(&dm_pitch);
        DM_Motor_SetZero(&dm_roll);
        /* 手册p.15: 0xFE将电机当前位置与目标均置0, 同步清STM32目标防止标零后立刻回弹 */
        g_arm_yaw     = 0.0f;
        g_arm_roll    = 0.0f;
        g_arm_yaw_v   = 0.0f;
        g_arm_roll_v  = 0.0f;
        g_arm_updated = 0U;
        g_arm_set_zero = 0U;
        return; /* 若同时置位save_zero, 留出间隔在下一拍执行 */
    }
    if (g_arm_save_zero)
    {
        /* 仅在失能状态下允许存Flash(手册p.17: 存储参数只在失能模式下生效) */
        if (!g_arm_enable && !arm_was_enabled)
        {
            DM_Motor_SaveZero(&dm_pitch);
            DM_Motor_SaveZero(&dm_roll);
            arm_save_tick = HAL_GetTick();
            arm_save_busy = 1U;
        }
        g_arm_save_zero = 0U;
        return;
    }

    if (g_arm_enable)
    {
        /* 上升沿: 使能, 若无新目标则同步当前反馈角防止上电/再使能猛甩 */
        if (!arm_was_enabled)
        {
            if (!g_arm_updated)
            {
                if (dm_pitch.feedback_valid)
                {
                    g_arm_yaw = dm_pitch.feedback_pos * ARM_RAD2DEG;
                }
                if (dm_roll.feedback_valid)
                {
                    g_arm_roll = dm_roll.feedback_pos * ARM_RAD2DEG;
                }
                g_arm_yaw_v  = 0.0f;
                g_arm_roll_v = 0.0f;
            }
            DM_Motor_Enable(&dm_pitch);
            DM_Motor_Enable(&dm_roll);
        }

        /* 若尚无新目标且速度为0: 持续对齐实际反馈角原地保持, 未收到首帧反馈前暂不下发0度目标 */
        if (!g_arm_updated && fabsf(g_arm_yaw_v) == 0.0f && fabsf(g_arm_roll_v) == 0.0f)
        {
            if (dm_pitch.feedback_valid)
            {
                g_arm_yaw = dm_pitch.feedback_pos * ARM_RAD2DEG;
            }
            if (dm_roll.feedback_valid)
            {
                g_arm_roll = dm_roll.feedback_pos * ARM_RAD2DEG;
            }
            if (!dm_pitch.feedback_valid && !dm_roll.feedback_valid)
            {
                arm_was_enabled = g_arm_enable;
                return;
            }
        }

        /* 防 NaN/Inf 穿透限位, 且对速度取绝对值(达妙位置速度模式要求 v_des >= 0) */
        float yaw    = g_arm_yaw;
        float roll   = g_arm_roll;
        float yaw_v  = g_arm_yaw_v;
        float roll_v = g_arm_roll_v;

        if (isfinite(yaw) && isfinite(roll) && isfinite(yaw_v) && isfinite(roll_v))
        {
            if (yaw  > ARM_YAW_MAX)  yaw  = ARM_YAW_MAX;
            if (yaw  < ARM_YAW_MIN)  yaw  = ARM_YAW_MIN;
            if (roll > ARM_ROLL_MAX) roll = ARM_ROLL_MAX;
            if (roll < ARM_ROLL_MIN) roll = ARM_ROLL_MIN;

            yaw_v  = fabsf(yaw_v);
            roll_v = fabsf(roll_v);

            /* 位置速度控制(奇偶拍错峰发送: 每轴250Hz, 避免多台达妙同拍连发丢帧) */
            arm_tx_toggle ^= 1U;
            if (arm_tx_toggle == 0U)
            {
                if (g_arm_updated || yaw_v > 0.0f || dm_pitch.feedback_valid)
                {
                    DM_Motor_SendPosSpeed(&dm_pitch,
                                          yaw  * ARM_DEG2RAD,
                                          yaw_v);
                }
            }
            else
            {
                if (g_arm_updated || roll_v > 0.0f || dm_roll.feedback_valid)
                {
                    DM_Motor_SendPosSpeed(&dm_roll,
                                          roll * ARM_DEG2RAD,
                                          roll_v);
                }
            }
        }
    }
    else
    {
        /* 下降沿: 失能并清除旧目标标志 */
        if (arm_was_enabled)
        {
            DM_Motor_Disable(&dm_pitch);
            DM_Motor_Disable(&dm_roll);
            g_arm_updated = 0U;
            arm_idle_poll_div = 0U;
        }
        else
        {
            /* 达妙反馈为问询式: 失能期间低频(单轴5Hz)交替发0xFD查询ERR/温度/在线状态 */
            if (++arm_idle_poll_div >= ARM_IDLE_POLL_DIV)
            {
                arm_idle_poll_div = 0U;
                arm_idle_poll_idx ^= 1U;
                if (arm_idle_poll_idx == 0U)
                {
                    DM_Motor_Disable(&dm_pitch);
                }
                else
                {
                    DM_Motor_Disable(&dm_roll);
                }
            }
        }
    }
    arm_was_enabled = g_arm_enable;
}


/* DM电机CAN接收回调(覆盖 can_bsp.c 中的weak定义) */
void dm_motor_rx_callback(void)
{
    uint32_t rx_id = 0;
    uint8_t buf[8];
    uint8_t len = fdcanx_receive(&hfdcan2, &rx_id, buf);
    if (len < 8U) return;

    DM_Motor_ParseFeedback(&dm_pitch, rx_id, buf);
    DM_Motor_ParseFeedback(&dm_roll,  rx_id, buf);
}
