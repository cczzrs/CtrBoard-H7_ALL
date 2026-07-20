#ifndef __CAN_BSP_H__
#define __CAN_BSP_H__
#include "main.h"
#include "fdcan.h"
#include "motor.h"

/* 已从 FDCAN FIFO0 成功取出的 8 字节 CAN 帧总数。 */
extern volatile uint32_t can_rx_count;

void fdcan_bsp_init(void);
void can_filter_init(void);
/* 向指定 FDCAN 外设发送一帧标准经典 CAN 数据。 */
uint8_t fdcanx_send_data(FDCAN_HandleTypeDef *hfdcan, uint32_t zhen_id, uint8_t *data, uint32_t len);
/* 从 FIFO0 读取完整 CAN 帧，同时保留 Identifier 和 DLC。 */
uint8_t fdcanx_receive(FDCAN_HandleTypeDef *hfdcan, MotorCanFrame *frame);
/* 三路 FDCAN 的 FIFO0 消息处理入口。 */
void fdcan1_rx_callback(void);
void fdcan2_rx_callback(void);
void fdcan3_rx_callback(void);

#endif /* __CAN_BSP_H_ */
