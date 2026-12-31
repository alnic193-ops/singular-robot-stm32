#include "key_task.h"
#include "adc.h"
#include "cmsis_os.h"
#include "bsp_user_key.h"
#include "bsp_buzzer.h"
#include "ws2812.h"
#include "chassis_task.h"
#include "arm_task.h"
#include "fun_test_task.h"
#include "can_bsp.h"

volatile float    vbus          = 0.0f;
volatile uint8_t  g_vbus_valid  = 0U;
volatile uint8_t  g_buzzer_mute = 0U;  // 短按板载按键(PA15)或在Watch写1静音蜂鸣器
volatile uint16_t adc_val[2]    = {0U, 0U};

static uint8_t led_prev_r = 255U;
static uint8_t led_prev_g = 255U;
static uint8_t led_prev_b = 255U;

static void KeyTask_SetLedIfChanged(uint8_t r, uint8_t g, uint8_t b)
{
    if (r != led_prev_r || g != led_prev_g || b != led_prev_b)
    {
        led_prev_r = r;
        led_prev_g = g;
        led_prev_b = b;
        WS2812_Ctrl(r, g, b);
    }
}

void KeyTask_Entry(void const * argument)
{
    /* USER CODE BEGIN KeyTask_Entry */
    (void)argument;

    BSP_Buzzer_Init();
    BSP_Buzzer_Off();

    /* 启动ADC1板载母线电压采样, 并关闭DMA HT/TC中断避免36kHz无效中断洪泛(硬件循环DMA静默刷新adc_val) */
    if (HAL_ADCEx_Calibration_Start(&hadc1, ADC_CALIB_OFFSET, ADC_SINGLE_ENDED) == HAL_OK &&
        HAL_ADC_Start_DMA(&hadc1, (uint32_t *)adc_val, 2U) == HAL_OK)
    {
        if (hadc1.DMA_Handle != NULL)
        {
            __HAL_DMA_DISABLE_IT(hadc1.DMA_Handle, DMA_IT_HT | DMA_IT_TC);
        }
        g_vbus_valid = 1U;
    }

    /* 上电自检阶段先显示蓝灯(等待电机2.3s初始化完成, 期间不蜂鸣) */
    KeyTask_SetLedIfChanged(0U, 0U, 15U);
    uint32_t boot_tick = HAL_GetTick();
    uint8_t  blink_cnt = 0U;

    /* Infinite loop (100ms 节拍, 低优先级, 不抢占核心控制任务) */
    for (;;)
    {
        /* 1. 板载按键短按切换蜂鸣器静音 */
        if (BSP_UserKey_Detect() == BUTTON_PRESSED)
        {
            g_buzzer_mute ^= 1U;
            if (g_buzzer_mute)
            {
                BSP_Buzzer_Off();
            }
        }

        /* 2. 板载母线电压滤波更新 (16bit ADC, 11倍分压比) */
        if (g_vbus_valid)
        {
            float raw_v = ((float)adc_val[0] * 3.3f / 65535.0f) * 11.0f;
            if (vbus < 0.1f)
            {
                vbus = raw_v;
            }
            else
            {
                vbus = 0.8f * vbus + 0.2f * raw_v;
            }
        }

        /* 3. 上电前3秒保持蓝灯待机, 避免初始化期间误报警 */
        if ((uint32_t)(HAL_GetTick() - boot_tick) < 3000U)
        {
            BSP_Buzzer_Off();
            osDelay(100);
            continue;
        }

        /* 4. 汇总整机健康状态驱动 WS2812 RGB + 蜂鸣器声光提示 */
        uint8_t any_fault = (g_chassis_fault || g_pump_fault || g_arm_fault) ? 1U : 0U;
        uint8_t any_dropped = 0U;
        uint8_t any_offline = 0U;
        uint8_t any_warning = (g_comm_timeout || g_can1_busoff_active || g_can2_busoff_active) ? 1U : 0U;

        for (uint8_t i = 0U; i < XLC_MOTOR_COUNT; i++)
        {
            if (!xlc_online[i])
            {
                any_offline = 1U;
                if (xlc_seen_online[i]) any_dropped = 1U;
            }
        }
        if (xlc_motor_1.status.warning || xlc_motor_2.status.warning ||
            xlc_motor_3.status.warning || xlc_motor_4.status.warning ||
            xlc_pump.status.warning)
        {
            any_warning = 1U;
        }
        for (uint8_t j = 0U; j < ARM_JOINT_COUNT; j++)
        {
            if (!dm_online[j])
            {
                any_offline = 1U;
                if (dm_seen_online[j]) any_dropped = 1U;
            }
        }

        blink_cnt = (uint8_t)((blink_cnt + 1U) % 10U);

        if (any_fault || any_dropped)
        {
            /* 故障或运行中掉线: 红灯快闪(200ms) + 间歇短鸣(每秒响100ms, 可静音) */
            if ((blink_cnt & 0x01U) == 0U) KeyTask_SetLedIfChanged(24U, 0U, 0U);
            else                           KeyTask_SetLedIfChanged(0U, 0U, 0U);

            if (!g_buzzer_mute && blink_cnt == 0U) BSP_Buzzer_On();
            else                                   BSP_Buzzer_Off();
        }
        else if (any_offline || any_warning)
        {
            /* 未全在线/警告/通信超时: 黄灯慢闪(500ms), 不鸣叫 */
            BSP_Buzzer_Off();
            if (blink_cnt < 5U) KeyTask_SetLedIfChanged(18U, 12U, 0U);
            else                KeyTask_SetLedIfChanged(0U, 0U, 0U);
        }
        else
        {
            /* 全部7台电机在线且无故障/警告: 绿灯常亮 */
            BSP_Buzzer_Off();
            KeyTask_SetLedIfChanged(0U, 15U, 0U);
        }

        osDelay(100);
    }
    /* USER CODE END KeyTask_Entry */
}




