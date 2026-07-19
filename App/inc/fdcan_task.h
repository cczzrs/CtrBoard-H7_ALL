#ifndef __FDCAN_TASK_H__
#define __FDCAN_TASK_H__

#include <stdint.h>

/* LCD 等其他任务只提交请求，实际 CAN 发送始终由 FDCAN 任务完成。 */
/* 请求使能或失能单台电机，enable 非零表示使能。 */
void FdcanTask_RequestMotorState(uint8_t motor_id, uint8_t enable);
/* 请求同时使能或失能全部七台电机。 */
void FdcanTask_RequestAllMotorState(uint8_t enable);
/* 请求读取单台电机详情页使用的七个寄存器。 */
void FdcanTask_RequestMotorRegisters(uint8_t motor_id);

#endif
