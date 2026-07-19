#include "can_bsp.h"
#include "motor.h"
#include "lcd_action.h"

extern motorOBJ motorOBJ_1;
extern motorOBJ motorOBJ_2;
extern motorOBJ motorOBJ_3;
extern motorOBJ motorOBJ_4;
extern motorOBJ motorOBJ_5;
extern motorOBJ motorOBJ_6;
extern motorOBJ motorOBJ_7;

/* CAN 接收总计数只在本文件定义一次，其他模块通过 can_bsp.h 引用。 */
volatile uint32_t can_rx_count = 0U;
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
	HAL_FDCAN_Start(&hfdcan1);                               //开启FDCAN
	HAL_FDCAN_Start(&hfdcan2);
	HAL_FDCAN_Start(&hfdcan3);
	HAL_FDCAN_ActivateNotification(&hfdcan1, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0);
	HAL_FDCAN_ActivateNotification(&hfdcan2, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0);
	HAL_FDCAN_ActivateNotification(&hfdcan3, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0);
}
/**
************************************************************************
* @brief:      	can_filter_init(void)
* @param:       void
* @retval:     	void
* @details:    	CAN滤波器初始化
************************************************************************
**/
void can_filter_init(void)
{
	FDCAN_FilterTypeDef fdcan_filter;
	
	fdcan_filter.IdType = FDCAN_STANDARD_ID;                       //标准ID
	fdcan_filter.FilterIndex = 0;                                  //滤波器索引                   
	fdcan_filter.FilterType = FDCAN_FILTER_RANGE;                  //滤波器类型
	fdcan_filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;           //过滤器0关联到FIFO0  
	fdcan_filter.FilterID1 = 0x0000;                               //32位ID
	fdcan_filter.FilterID2 = 0x07FF;                               // receive all standard IDs
	if(HAL_FDCAN_ConfigFilter(&hfdcan1,&fdcan_filter)!=HAL_OK ||
	   HAL_FDCAN_ConfigFilter(&hfdcan2,&fdcan_filter)!=HAL_OK ||
	   HAL_FDCAN_ConfigFilter(&hfdcan3,&fdcan_filter)!=HAL_OK)
	{
		LCD_Action_RecordHeartbeat(1U);
		Error_Handler();
	}
	HAL_FDCAN_ConfigFifoWatermark(&hfdcan1, FDCAN_CFG_RX_FIFO0, 1);
	HAL_FDCAN_ConfigFifoWatermark(&hfdcan2, FDCAN_CFG_RX_FIFO0, 1);
	HAL_FDCAN_ConfigFifoWatermark(&hfdcan3, FDCAN_CFG_RX_FIFO0, 1);
}
/**
		CAN 帧
		├── 帧 ID（Identifier）
		├── 帧类型（标准帧/扩展帧、数据帧/远程帧）
		├── 数据长度（DLC）
		└── 数据区 D0～D7

		hfdcan  // 使用 FDCAN1、FDCAN2 或 FDCAN3
		id      // CAN 帧 ID，不在 data[8] 里面
		data    // 8 字节数据区 D0～D7
		len     // 数据长度，当前为 8
 */
/**
************************************************************************
* @brief:      	fdcanx_send_data(FDCAN_HandleTypeDef *hfdcan, uint16_t id, uint8_t *data, uint32_t len)
* @param:       hfdcan：FDCAN句柄
* @param:       id：CAN设备ID
* @param:       data：发送的数据
* @param:       len：发送的数据长度
* @retval:     	void
* @details:    	发送数据
************************************************************************
**/
uint8_t fdcanx_send_data(FDCAN_HandleTypeDef *hfdcan, uint16_t zhenId, uint8_t *data, uint32_t len)
{	
	FDCAN_TxHeaderTypeDef TxHeader;

	/**
		TxHeader.Identifier = id;                  // CAN 帧 ID
		TxHeader.IdType = FDCAN_STANDARD_ID;        // 11 位标准帧 ID
		TxHeader.TxFrameType = FDCAN_DATA_FRAME;    // 数据帧
		TxHeader.DataLength = len << 16;            // DLC
		TxHeader.FDFormat = FDCAN_CLASSIC_CAN;      // 经典 CAN
		TxHeader.BitRateSwitch = FDCAN_BRS_OFF;     // 不使用波特率切换
		*/
  TxHeader.Identifier = zhenId;
  TxHeader.IdType = FDCAN_STANDARD_ID;																// 标准ID 
  TxHeader.TxFrameType = FDCAN_DATA_FRAME;														// 数据帧 
  TxHeader.DataLength = len << 16;																		// 发送数据长度 
  TxHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;										// 设置错误状态指示 								
  TxHeader.BitRateSwitch = FDCAN_BRS_ON; // FD加速格式 
  //   TxHeader.FDFormat = FDCAN_CLASSIC_CAN;															// 普通CAN格式 
  TxHeader.FDFormat = FDCAN_FD_CAN; // FD_CAN 
  TxHeader.TxEventFifoControl = FDCAN_NO_TX_EVENTS;										// 用于发送事件FIFO控制, 不存储 
  TxHeader.MessageMarker = 0x00; 			// 用于复制到TX EVENT FIFO的消息Maker来识别消息状态，范围0到0xFF                
    
	if(HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &TxHeader, data)!=HAL_OK) 
		return 1;//发送

	return 0;	
}
/**
************************************************************************
* @brief:      	fdcanx_receive(FDCAN_HandleTypeDef *hfdcan, uint8_t *buf)
* @param:       hfdcan：FDCAN句柄
* @param:       buf：接收数据缓存
* @retval:     	接收的数据长度
* @details:    	接收数据
************************************************************************
**/
uint8_t fdcanx_receive(FDCAN_HandleTypeDef *hfdcan, MotorCanFrame *frame)
{	
	FDCAN_RxHeaderTypeDef fdcan_RxHeader;
	if (frame == NULL) return 0U;
  /* HAL 同时给出帧头和数据；这里将两部分保存到同一个 MotorCanFrame 。 */
  if(HAL_FDCAN_GetRxMessage(hfdcan,FDCAN_RX_FIFO0, &fdcan_RxHeader, frame->data)!=HAL_OK)
		return 0;//接收数据
  frame->identifier = (uint16_t)fdcan_RxHeader.Identifier;
  frame->dlc = (uint8_t)(fdcan_RxHeader.DataLength >> 16);
  return frame->dlc;
}
/**
************************************************************************
* @brief:      	HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
* @param:       hfdcan；FDCAN句柄
* @param:       RxFifo0ITs：中断标志位
* @retval:     	void
* @details:    	HAL库的FDCAN中断回调函数
************************************************************************
**/
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
	// HAL_GPIO_WritePin(GPIOC, GPIO_PIN_15, GPIO_PIN_SET); // 板载红灯亮起
	LCD_Action_RecordHeartbeat(1U);
  if((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) != RESET)
  {
		if(hfdcan == &hfdcan1)
		{
			fdcan1_rx_callback();
		}
		if(hfdcan == &hfdcan2)
		{
			fdcan2_rx_callback();
		}
		if(hfdcan == &hfdcan3)
		{
			fdcan3_rx_callback();
		}
	}
}
/**
************************************************************************
* @brief:      	fdcan_rx_callback(void)
* @param:       void
* @retval:     	void
* @details:    	供用户调用的接收弱函数
************************************************************************
**/
/**
 * @brief 根据电机 ID 和物理总线查找电机对象。
 * @details FDCAN1 只接受电机 1~4，FDCAN2 只接受电机 5~7，避免跨总线误更新。
 */
static motorOBJ *motor_from_id(uint8_t id, FDCAN_HandleTypeDef *hfdcan)
{
	if (hfdcan == &hfdcan1) {
		if (id == 1U) return &motorOBJ_1;
		if (id == 2U) return &motorOBJ_2;
		if (id == 3U) return &motorOBJ_3;
		if (id == 4U) return &motorOBJ_4;
	} else if (hfdcan == &hfdcan2) {
		if (id == 5U) return &motorOBJ_5;
		if (id == 6U) return &motorOBJ_6;
		if (id == 7U) return &motorOBJ_7;
	}
	return NULL;
}
/**
 * @brief 将完整接收帧分发到寄存器或 MIT 解析流程。
 * @details 未知帧不会修改任何电机状态。
 */
static void dispatch_motor_frame(FDCAN_HandleTypeDef *hfdcan, const MotorCanFrame *frame)
{
    MotorRegisterFrame register_frame;
    MotorMitFeedback feedback;

	/* 能进入本函数说明 HAL 已从 FIFO0 成功取出一个完整的 8 字节帧。 */
	// ++can_rx_count;
	
	if (MOTOR_ParseRegisterFrame(frame, &register_frame)) {
		/* 寄存器响应只更新寄存器缓存，不更新时间敏感的 MIT 在线状态。 */
		// HAL_GPIO_WritePin(GPIOC, GPIO_PIN_15, GPIO_PIN_SET); // 板载红灯亮起
		motorOBJ *motor = motor_from_id((uint8_t)register_frame.motor_id, hfdcan);
		if (motor != NULL && MOTOR_ApplyRegisterFrame(motor, &register_frame, HAL_GetTick())) {
			/* 每台电机只累计真正属于自己的有效寄存器响应。 */
			motor->count += 0.1f;
		}
		++can_rx_count;

	} else if (MOTOR_ParseMitFeedback(frame, &feedback)) {
		/* MIT 反馈更新实时状态，并记录原始帧及接收时间。 */
		motorOBJ *motor = motor_from_id(feedback.id, hfdcan);
		if (motor != NULL) {
			MOTOR_FeedbackParse(motor, feedback);
			MOTOR_RecordRx(motor, frame->data, HAL_GetTick());
			/* MIT 电机 ID 与物理总线均匹配后，累计该电机的接收计数。 */
			motor->count += 0.1f;
		}
	}
}

MotorCanFrame rx_frame1;
/* 排空 FDCAN1 FIFO0，并逐帧执行统一协议分发。 */
void fdcan1_rx_callback(void)
{
	while (HAL_FDCAN_GetRxFifoFillLevel(&hfdcan1, FDCAN_RX_FIFO0) > 0U)
	{
		if (fdcanx_receive(&hfdcan1, &rx_frame1) != MOTOR_CAN_DATA_LENGTH) continue;
		dispatch_motor_frame(&hfdcan1, &rx_frame1);
		
	}
}

MotorCanFrame rx_frame2;
/* 排空 FDCAN2 FIFO0，并逐帧执行统一协议分发。 */
void fdcan2_rx_callback(void)
{
	while (HAL_FDCAN_GetRxFifoFillLevel(&hfdcan2, FDCAN_RX_FIFO0) > 0U)
	{
		if (fdcanx_receive(&hfdcan2, &rx_frame2) != MOTOR_CAN_DATA_LENGTH) continue;
		dispatch_motor_frame(&hfdcan2, &rx_frame2);
	}
}

MotorCanFrame rx_frame3;
/* FDCAN3 当前不接电机，只负责排空 FIFO，防止接收队列阻塞。 */
void fdcan3_rx_callback(void)
{
	while (HAL_FDCAN_GetRxFifoFillLevel(&hfdcan3, FDCAN_RX_FIFO0) > 0U) {
		(void)fdcanx_receive(&hfdcan3, &rx_frame3);
	}
}
