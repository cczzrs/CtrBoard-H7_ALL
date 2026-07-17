#ifndef __FDCAN_TASK_H__
#define __FDCAN_TASK_H__

#include <stdint.h>

/* LCD 等其他任务只提交请求，实际 CAN 发送始终由 FDCAN 任务完成。 */
void FdcanTask_RequestMotorState(uint8_t motor_id, uint8_t enable);
void FdcanTask_RequestAllMotorState(uint8_t enable);

#endif
