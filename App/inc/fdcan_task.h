#ifndef __FDCAN_TASK_H__
#define __FDCAN_TASK_H__

#include "fdcan.h"
#include "motor.h"
#include <stdint.h>

/* FDCAN 任务相关的电机结构体。只存储指向对象的指针 */
typedef struct {
    motorOBJ *motor;      /* 电机对象指针。 */
    FDCAN_HandleTypeDef *fdcan;
    
}motorFDCAN;

/* LCD 等其他任务只提交请求，实际 CAN 发送始终由 FDCAN 任务完成。 */
/* motor_id 是 1~MOTOR_COUNT 的逻辑槽位，不是实际 ESC_ID；enable 非零表示使能。 */
void FdcanTask_RequestMotorState(uint8_t motor_id, uint8_t enable);
/* 请求同时使能或失能全部七台电机。 */
void FdcanTask_RequestAllMotorState(uint8_t enable);
/* 清除待执行使能请求并请求全部七台电机失能；不受租约门控。 */
void FdcanTask_RequestSafetyStop(void);
/* motor_id 是 1~MOTOR_COUNT 的逻辑槽位；请求读取该电机的七个寄存器。 */
void FdcanTask_RequestMotorRegisters(uint8_t motor_id);

#endif
