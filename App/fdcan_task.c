#include "fdcan_task.h"
#include "cmsis_os.h"
#include "can_bsp.h"
#include "fdcan.h"
#include "motor.h"
#include "ws2812.h"
#include "xintiao_task.h"
#include <string.h>

/* USER CODE BEGIN 0 */

// uint8_t tx_data[8] = {0};

/* 每一位对应一台电机；其他任务只置位，FDCAN 任务读取并清零。 */
static volatile uint8_t enable_request_mask;
static volatile uint8_t disable_request_mask;
static volatile uint8_t register_request_mask;

static motorFDCAN motor_fdcan_s[MOTOR_COUNT];
/**
     进行can通信，获取电机的
     电机状态，电机功率，电机温度，电机位置，
     电机等预设参数，电机MIT参数，电机安全位，
 */

/**
 * @brief 提交单台电机使能/失能请求。
 * @details 使用关中断临界区保护位掩码，避免 LCD 与 FDCAN 任务并发修改。
 */
void FdcanTask_RequestMotorState(uint8_t motor_id, uint8_t enable)
{
    if (motor_id < 1U || motor_id > MOTOR_COUNT) return;
    if (enable && !XintiaoTask_IsLeaseActive()) return;
    uint8_t bit = (uint8_t)(1U << (motor_id - 1U));
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if (enable) {
        enable_request_mask |= bit;
        disable_request_mask &= (uint8_t)~bit;
    } else {
        disable_request_mask |= bit;
        enable_request_mask &= (uint8_t)~bit;
    }
    if (!primask) __enable_irq();
}

/** @brief 提交全部电机使能或失能请求。 */
void FdcanTask_RequestAllMotorState(uint8_t enable)
{
    if (enable && !XintiaoTask_IsLeaseActive()) return;
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if (enable) {
        enable_request_mask = (uint8_t)((1U << MOTOR_COUNT) - 1U);
        disable_request_mask = 0U;
    } else {
        disable_request_mask = (uint8_t)((1U << MOTOR_COUNT) - 1U);
        enable_request_mask = 0U;
    }
    if (!primask) __enable_irq();
}

/** @brief 最高优先级安全停止请求：清除全部使能请求并请求七台电机失能。 */
void FdcanTask_RequestSafetyStop(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    enable_request_mask = 0U;
    disable_request_mask = (uint8_t)((1U << MOTOR_COUNT) - 1U);
    if (!primask) __enable_irq();
}

/** @brief 提交一次性寄存器详情读取请求。 */
void FdcanTask_RequestMotorRegisters(uint8_t motor_id)
{
    if (motor_id < 1U || motor_id > MOTOR_COUNT) return;
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    register_request_mask |= (uint8_t)(1U << (motor_id - 1U));
    if (!primask) __enable_irq();
}

/** @brief 根据 ESC_ID 获取对应的 fdcan 接口 不要删除该函数 */
static FDCAN_HandleTypeDef *fdcan_by_id(uint32_t ESC_ID)
{
    for (uint8_t i = 0U; i < MOTOR_COUNT; ++i) {
        motorFDCAN *pair = &motor_fdcan_s[i];
        if (pair->motor != NULL && pair->fdcan != NULL &&
            ESC_ID == pair->motor->ESC_ID) {
            return pair->fdcan;
        }
    }
    return NULL;
}

/**
 * @brief 取出并处理待执行的 MIT [使能/失能] 请求。
 * @details 先原子复制并清空掩码，再在临界区外发送 CAN，缩短关中断时间。
 */
static void process_motor_state_requests(void)
{
    uint8_t enable_mask;
    uint8_t disable_mask;
    uint8_t frame[8];
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    enable_mask = enable_request_mask;
    disable_mask = disable_request_mask;
    enable_request_mask = 0U;
    disable_request_mask = 0U;
    if (!primask) __enable_irq();

    /* 请求入队后若租约已经失效，禁止使能并转为安全失能。 */
    if (!XintiaoTask_IsLeaseActive()) {
        disable_mask |= enable_mask;
        enable_mask = 0U;
    }

    for (uint8_t i = 0U; i < MOTOR_COUNT; ++i) {
        uint8_t bit = (uint8_t)(1U << i);
        motorFDCAN *pair = &motor_fdcan_s[i];

        if (pair->motor == NULL || pair->fdcan == NULL) continue;
        if (enable_mask & bit) {
            if (XintiaoTask_IsLeaseActive()) {
                MOTOR_GetEnableFrame(frame);
            } else {
                MOTOR_GetDisableFrame(frame);
            }
            (void)fdcanx_send_data(pair->fdcan, pair->motor->ESC_ID, frame, 8U);
        } else if (disable_mask & bit) {
            MOTOR_GetDisableFrame(frame);
            (void)fdcanx_send_data(pair->fdcan, pair->motor->ESC_ID, frame, 8U);
        }
    }
}

/**
 * @brief 为被请求的电机发送共享数据集中的全部寄存器读取帧。
 * @details 每个请求只消费一次；RID 和发送数量统一来自 motor.c 的全局定义表。
 */
static void process_motor_register_requests(void)
{
    uint8_t request_mask;
    uint32_t primask = __get_PRIMASK();

    __disable_irq();
    request_mask = register_request_mask;
    register_request_mask = 0U;
    if (!primask) __enable_irq();

    if (request_mask == 0U) return;

    /* 逐个处理被置位的电机，并遍历全局共享寄存器数据集。 */
    for (uint8_t i = 0U; i < MOTOR_COUNT; ++i) {
        uint8_t bit = (uint8_t)(1U << i);
        motorFDCAN *pair = &motor_fdcan_s[i];

        if ((request_mask & bit) == 0U) continue;
        if (pair->motor == NULL || pair->fdcan == NULL) continue;

        for (uint8_t index = 3U; index < g_motor_register_definition_count; ++index) {
            MotorCanFrame frame;
            uint8_t rid = g_motor_register_definitions[index].rid;
            if (MOTOR_BuildRegisterReadFrame(pair->motor->ESC_ID, rid, &frame)) {
                (void)fdcanx_send_data(pair->fdcan, frame.identifier, frame.data, frame.dlc);
            }
        }
    }
}

/* USER CODE END 0 */

/*
    ！数据洁癖！ - // 电机使能时 才发送 MIT 控制数据，且不发送与上次相同的数据
 */
uint8_t motor_MIT_send_data(uint32_t motor_id, uint8_t *data, uint32_t now)
{
    uint8_t ret = -1; // 电机失能
    motorOBJ *m = motor_by_id(motor_id);
    if (m->_state == 1U && m->last_tx_frame != data) { // 电机使能时 才发送 MIT 控制数据，且不发送与上次相同的数据
        ret = fdcanx_send_data(fdcan_by_id(motor_id), motor_id, data, MOTOR_CAN_DATA_LENGTH);
        if (ret == HAL_OK) {
            MOTOR_RecordTx(m, data, now);
        }
    }
    return ret;
}

static const uint32_t control_period_ms = 300U;
static const uint8_t ramp_duration_seconds = 36U; // 72U;
// 7F FF 7F F0 00 00 08 48
uint8_t control_frame[MOTOR_CAN_DATA_LENGTH] = {0x7FU, 0xFFU, 0x7FU, 0xF0U, 0x00U, 0x00U, 0x08U, 0x20U};
uint8_t control_frame_[MOTOR_CAN_DATA_LENGTH] = {0x7FU, 0xFFU, 0x7FU, 0xF0U, 0x00U, 0x00U, 0x07U, 0xD0U};
int8_t tail_step = -1;
uint8_t ramp_elapsed_seconds = 0U;
uint32_t last_control_tick = 0U;
uint8_t control_frame_send[MOTOR_CAN_DATA_LENGTH];
/*
 * 电机 1 每秒发送一次测试控制帧。末字节每次改变 1，
 * 连续递增 90 次后改为递减，再递减 90 次后循环。
 */
static void motor_MIT_test(void)
{
    uint32_t now = HAL_GetTick();
    
    if ((uint32_t)(now - last_control_tick) >= control_period_ms) {
        uint32_t ESC_ID_1 = 0x01U;
        uint32_t ESC_ID_2 = 0x02U;
        last_control_tick = now;
        if (ramp_elapsed_seconds == 0U || ramp_elapsed_seconds >= ramp_duration_seconds) {
            ramp_elapsed_seconds = 1U;
            tail_step = (int8_t)-tail_step;
            memcpy(control_frame_send,
                    tail_step > 0 ? control_frame : control_frame_,
                    sizeof(control_frame_send));
        }
        motor_MIT_send_data(ESC_ID_1, control_frame_send, now);
        motor_MIT_send_data(ESC_ID_2, control_frame_send, now);

        control_frame_send[MOTOR_CAN_DATA_LENGTH - 1U] =
            (uint8_t)((int16_t)control_frame_send[MOTOR_CAN_DATA_LENGTH - 1U] + tail_step);
        ++ramp_elapsed_seconds;
    }
}

/** 设置每个电机 ESC_ID 并 匹配对应 fdcan接口 。motor, fdcan 只存储指向对象的指针 */
static void MOTOR_Init_Pair(uint8_t i, uint32 ESC_ID, motorOBJ *motor, FDCAN_HandleTypeDef *fdcan) {
    if (i >= MOTOR_COUNT || motor == NULL || fdcan == NULL) return;
    MOTOR_Init(motor, ESC_ID);
    motor_fdcan_s[i].motor = motor;
    motor_fdcan_s[i].fdcan = fdcan;
}
/* USER CODE BEGIN Header_FdcanTask_Entry */
/**
* @brief Function implementing the FdcanTask thread.
* @param argument: Not used
* @retval None
        // 反馈 05 9F 7F 7F F7 FE 22 20
*/
/* USER CODE END Header_FdcanTask_Entry */
void FdcanTask_Entry(void const * argument)
{
    /* USER CODE BEGIN FdcanTask_Entry */
    (void)argument;

    // 1. 先初始化全部电机对象并分配 FDCAN，再开启 CAN 中断。
    MOTOR_Init_Pair(0, 0x01U, motor_by_i(0), &hfdcan1);
    MOTOR_Init_Pair(1, 0x02U, motor_by_i(1), &hfdcan1);
    MOTOR_Init_Pair(2, 0x03U, motor_by_i(2), &hfdcan1);
    MOTOR_Init_Pair(3, 0x04U, motor_by_i(3), &hfdcan1);
    MOTOR_Init_Pair(4, 0x05U, motor_by_i(4), &hfdcan2);
    MOTOR_Init_Pair(5, 0x06U, motor_by_i(5), &hfdcan2);
    MOTOR_Init_Pair(6, 0x07U, motor_by_i(6), &hfdcan2);
    fdcan_bsp_init(); // Fdcan初始化

    osDelay(3000); // 等待板子初始化输出电源 24V 给电机
    /* 启动后通过统一请求通道读取全部电机寄存器。 */
    // for (uint8_t id = 1U; id <= MOTOR_COUNT; ++id) {
    //     FdcanTask_RequestMotorRegisters(id);
    // }
    // process_motor_register_requests();

    /* 上电保持失能。有效租约仅开放人工使能请求，不会自动使能或产生动作。 */
    FdcanTask_RequestSafetyStop();
    /* Infinite loop */
    for(;;)
    {
        process_motor_state_requests();
        process_motor_register_requests();
        motor_MIT_test();
        /* 100 Hz处理安全状态、电机使能/失能和只读寄存器请求。 */
        osDelay(10);
    }
    /* USER CODE END FdcanTask_Entry */
}
