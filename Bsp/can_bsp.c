#include "can_bsp.h"

volatile uint32_t g_can1_busoff_cnt    = 0U;
volatile uint32_t g_can2_busoff_cnt    = 0U;
volatile uint8_t  g_can1_busoff_active = 0U;
volatile uint8_t  g_can2_busoff_active = 0U;
volatile uint32_t g_can1_tx_err_cnt    = 0U;
volatile uint32_t g_can2_tx_err_cnt    = 0U;

static void fdcan_recover_if_busoff(FDCAN_HandleTypeDef *hfdcan,
                                    volatile uint32_t *cnt,
                                    volatile uint8_t *active)
{
	FDCAN_ProtocolStatusTypeDef status;
	if (HAL_FDCAN_GetProtocolStatus(hfdcan, &status) == HAL_OK)
	{
		if (status.BusOff != 0U)
		{
			if (active != NULL) { *active = 1U; }
			if (cnt != NULL)    { (*cnt)++; }
			/* RM0468: Bus-Off时硬件自动置位CCCR.INIT, 清零即可启动128x11隐性位恢复序列 */
			CLEAR_BIT(hfdcan->Instance->CCCR, FDCAN_CCCR_INIT);
		}
		else
		{
			if (active != NULL) { *active = 0U; }
		}
	}
}

void can_bsp_check_busoff(void)
{
	fdcan_recover_if_busoff(&hfdcan1, &g_can1_busoff_cnt, &g_can1_busoff_active);
	fdcan_recover_if_busoff(&hfdcan2, &g_can2_busoff_cnt, &g_can2_busoff_active);
}
/**
************************************************************************
* @brief:      	can_bsp_init(void)
* @param:       void
* @retval:     	void
* @details:    	CAN 使能
************************************************************************
**/
void can_bsp_init(void)
{
	can_filter_init();
	HAL_FDCAN_Start(&hfdcan1);
	HAL_FDCAN_Start(&hfdcan2);
	HAL_FDCAN_ActivateNotification(&hfdcan1, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0);
	HAL_FDCAN_ActivateNotification(&hfdcan2, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0);
	/* FDCAN3 当前未接外设且未配置滤波器, 不启动中断以免悬空引脚受干扰触发异常中断 */
}
/**
************************************************************************
* @brief:      	can_filter_init(void)
* @param:       void
* @retval:     	void
* @details:    	CAN过滤器初始化，放行全部标准CAN ID (0x000~0x7FF)
************************************************************************
**/
void can_filter_init(void)
{
	FDCAN_FilterTypeDef fdcan_filter;

	fdcan_filter.IdType = FDCAN_STANDARD_ID;
	fdcan_filter.FilterIndex = 0;
	fdcan_filter.FilterType = FDCAN_FILTER_RANGE;
	fdcan_filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
	fdcan_filter.FilterID1 = 0x0000;
	fdcan_filter.FilterID2 = 0x07FF;                      // 放行 0x000~0x7FF 全部标准CAN ID
	if(HAL_FDCAN_ConfigFilter(&hfdcan1,&fdcan_filter)!=HAL_OK)
	{
		Error_Handler();
	}
	HAL_FDCAN_ConfigFifoWatermark(&hfdcan1, FDCAN_CFG_RX_FIFO0, 1);

	/* FDCAN2 滤波器(DM电机) */
	fdcan_filter.FilterIndex = 0;
	fdcan_filter.FilterID1 = 0x0000;
	fdcan_filter.FilterID2 = 0x07FF;
	if(HAL_FDCAN_ConfigFilter(&hfdcan2,&fdcan_filter)!=HAL_OK)
	{
		Error_Handler();
	}
	HAL_FDCAN_ConfigFifoWatermark(&hfdcan2, FDCAN_CFG_RX_FIFO0, 1);
}
/**
************************************************************************
* @brief:      	fdcanx_send_data(FDCAN_HandleTypeDef *hfdcan, uint32_t id, uint8_t *data, uint32_t len)
* @param:       hfdcan: FDCAN句柄
* @param:       id: CAN设备ID (32位, 兼容扩展帧)
* @param:       data: 发送的数据
* @param:       len: 发送的数据长度(DLC)
* @retval:     	0-成功 1-失败
* @details:    	发送数据帧
************************************************************************
**/
uint8_t fdcanx_send_data(FDCAN_HandleTypeDef *hfdcan, uint32_t id, uint8_t *data, uint32_t len)
{
	FDCAN_TxHeaderTypeDef TxHeader;

	if (hfdcan == NULL || data == NULL || len > 8U)
		return 1;

	TxHeader.Identifier = id;
	TxHeader.IdType = FDCAN_STANDARD_ID;
	TxHeader.TxFrameType = FDCAN_DATA_FRAME;
	TxHeader.DataLength = len << 16;
	TxHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
	TxHeader.BitRateSwitch = FDCAN_BRS_OFF;
	TxHeader.FDFormat = FDCAN_CLASSIC_CAN;
	TxHeader.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
	TxHeader.MessageMarker = 0x00;

	if(HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &TxHeader, data)!=HAL_OK)
	{
		if (hfdcan == &hfdcan1)      { g_can1_tx_err_cnt++; }
		else if (hfdcan == &hfdcan2) { g_can2_tx_err_cnt++; }
		return 1;
	}
	return 0;
}
/**
************************************************************************
* @brief:      	fdcanx_receive(FDCAN_HandleTypeDef *hfdcan, uint32_t *rx_id, uint8_t *buf)
* @param:       hfdcan: FDCAN句柄
* @param:       rx_id: [输出] 接收到的CAN ID
* @param:       buf: 接收数据缓冲区
* @retval:     	接收到的数据长度(DLC), 0表示无数据
* @details:    	从FIFO0读取一帧CAN消息
************************************************************************
**/
uint8_t fdcanx_receive(FDCAN_HandleTypeDef *hfdcan, uint32_t *rx_id, uint8_t *buf)
{
	FDCAN_RxHeaderTypeDef fdcan_RxHeader;
	if(HAL_FDCAN_GetRxMessage(hfdcan,FDCAN_RX_FIFO0, &fdcan_RxHeader, buf)!=HAL_OK)
		return 0;
	if(rx_id != NULL) *rx_id = fdcan_RxHeader.Identifier;
	return fdcan_RxHeader.DataLength>>16;
}
/**
************************************************************************
* @brief:      	HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
* @param:       hfdcan: FDCAN句柄
* @param:       RxFifo0ITs: 中断标志位
* @retval:     	void
* @details:    	HAL库FDCAN中断回调函数
************************************************************************
**/
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
	if((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) != RESET)
	{
		uint32_t max_loop = 32U;
		while (HAL_FDCAN_GetRxFifoFillLevel(hfdcan, FDCAN_RX_FIFO0) > 0U && max_loop-- > 0U)
		{
			if(hfdcan == &hfdcan1)
			{
				fdcan1_rx_callback();
			}
			else if(hfdcan == &hfdcan2)
			{
				dm_motor_rx_callback();
			}
			else if(hfdcan == &hfdcan3)
			{
				fdcan3_rx_callback();
			}
		}
	}
}
/**
************************************************************************
* @brief:      	fdcan1/2/3_rx_callback(void)
* @param:       void
* @retval:     	void
* @details:    	用户层CAN接收回调, 此处分发到各电机解析
************************************************************************
**/
uint8_t rx_data1[8] = {0};
__attribute__((weak)) void fdcan1_rx_callback(void)
{
	uint32_t rx_id = 0;
	uint8_t len = fdcanx_receive(&hfdcan1, &rx_id, rx_data1);
	(void)len;
}

uint8_t rx_data2[8] = {0};
void fdcan2_rx_callback(void)
{
	uint32_t rx_id = 0;
	uint8_t len = fdcanx_receive(&hfdcan2, &rx_id, rx_data2);
	(void)len;
}

uint8_t rx_data3[8] = {0};
void fdcan3_rx_callback(void)
{
	uint32_t rx_id = 0;
	uint8_t len = fdcanx_receive(&hfdcan3, &rx_id, rx_data3);
	(void)len;
}

__attribute__((weak)) void dm_motor_rx_callback(void)
{
    uint32_t rx_id = 0;
    uint8_t buf[8];
    fdcanx_receive(&hfdcan2, &rx_id, buf);
}
