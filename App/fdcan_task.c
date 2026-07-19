#include "fdcan_task.h"
#include "cmsis_os.h"
#include "can_bsp.h"
#include "motor.h"
#include "ws2812.h"

/* USER CODE BEGIN 0 */

uint8_t tx_data[8] = {0};
motorOBJ motorOBJ_1;
motorOBJ motorOBJ_2;
motorOBJ motorOBJ_3;
motorOBJ motorOBJ_4;
motorOBJ motorOBJ_5;
motorOBJ motorOBJ_6;
motorOBJ motorOBJ_7;

/* 每一位对应一台电机；其他任务只置位，FDCAN 任务读取并清零。 */
static volatile uint8_t enable_request_mask;
static volatile uint8_t disable_request_mask;
static volatile uint8_t register_request_mask;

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
    if (motor_id < 1U || motor_id > 7U) return;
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
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if (enable) {
        enable_request_mask = 0x7FU;
        disable_request_mask = 0U;
    } else {
        disable_request_mask = 0x7FU;
        enable_request_mask = 0U;
    }
    if (!primask) __enable_irq();
}

/** @brief 提交一次性寄存器详情读取请求。 */
void FdcanTask_RequestMotorRegisters(uint8_t motor_id)
{
    if (motor_id < 1U || motor_id > 7U) return;
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    register_request_mask |= (uint8_t)(1U << (motor_id - 1U));
    if (!primask) __enable_irq();
}

/** @brief 根据逻辑编号返回全局电机对象。 */
static motorOBJ *motor_by_id(uint8_t id)
{
    switch (id) {
        case 1U: return &motorOBJ_1; case 2U: return &motorOBJ_2;
        case 3U: return &motorOBJ_3; case 4U: return &motorOBJ_4;
        case 5U: return &motorOBJ_5; case 6U: return &motorOBJ_6;
        default: return &motorOBJ_7;
    }
}

/** @brief 电机 1~4 使用 FDCAN1，电机 5~7 使用 FDCAN2。 */
static FDCAN_HandleTypeDef *can_by_id(uint8_t id)
{
    return id <= 4U ? &hfdcan1 : &hfdcan2;
}

/**
 * @brief 取出并处理待执行的 MIT 使能/失能请求。
 * @details 先原子复制并清空掩码，再在临界区外发送 CAN，缩短关中断时间。
 */
static void process_motor_state_requests(void)
{
    // uint8_t enable_mask;
    // uint8_t disable_mask;
    // uint8_t frame[8];
    // uint32_t primask = __get_PRIMASK();
    // __disable_irq();
    // enable_mask = enable_request_mask;
    // disable_mask = disable_request_mask;
    // enable_request_mask = 0U;
    // disable_request_mask = 0U;
    // if (!primask) __enable_irq();

    // if (enable_mask & bit) {
    //     MOTOR_GetEnableFrame(frame);
    //     (void)fdcanx_send_data(can_by_id(id), zhen_id, frame, 8U);
    // } else if (disable_mask & bit) {
    //     MOTOR_GetDisableFrame(frame);
    //     (void)fdcanx_send_data(can_by_id(id), zhen_id, frame, 8U);
    // }
}

/**
 * @brief 为被请求的电机发送共享数据集中的全部寄存器读取帧。
 * @details 每个请求只消费一次；RID 和发送数量统一来自 motor.c 的全局定义表。
 */
static void process_motor_register_requests(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    uint8_t request_mask = register_request_mask;
    register_request_mask = 0U;
    if (!primask) __enable_irq();

HAL_FDCAN_ConfigInterruptLines(
    &hfdcan1,
    FDCAN_IT_RX_FIFO0_NEW_MESSAGE,
    FDCAN_INTERRUPT_LINE0
);

HAL_FDCAN_ActivateNotification(
    &hfdcan1,
    FDCAN_IT_RX_FIFO0_NEW_MESSAGE,
    0U
);

    /* 逐个处理被置位的电机，并遍历全局共享寄存器数据集。 */
    for (uint8_t id = 1U; id <= 7U; ++id) {
        if ((request_mask & (uint8_t)(1U << (id - 1U))) == 0U) continue;
        motorOBJ *motor = motor_by_id(id);
        for (uint8_t index = 3U; index < g_motor_register_definition_count; ++index) {
            MotorCanFrame frame;
            uint8_t rid = g_motor_register_definitions[index].rid;
            if (MOTOR_BuildRegisterReadFrame((uint16_t)motor->ESC_ID, rid, &frame, MOTOR_REGISTER_SEND_FRAME_ID)) {
                (void)fdcanx_send_data(can_by_id(id), frame.identifier, frame.data, frame.dlc);
            }
        }
    }
}

/* USER CODE END 0 */

/* USER CODE BEGIN Header_FdcanTask_Entry */
/**
* @brief Function implementing the FdcanTask thread. 
        ## can通信系统模式设置 TODO
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_FdcanTask_Entry */
void FdcanTask_Entry(void const * argument)
{
    /* USER CODE BEGIN FdcanTask_Entry */
    (void)argument;
    can_bsp_init(); // Fdcan初始化
    
    // 1. 电机数据结构初始化
    MOTOR_Init(&motorOBJ_1, 0x01);
    MOTOR_Init(&motorOBJ_2, 0x02);
    MOTOR_Init(&motorOBJ_3, 0x03);
    MOTOR_Init(&motorOBJ_4, 0x04);
    MOTOR_Init(&motorOBJ_5, 0x05);
    MOTOR_Init(&motorOBJ_6, 0x06);
    MOTOR_Init(&motorOBJ_7, 0x07);
    
    // 指示灯初始化
    // WS2812_Ctrl(10, 0, 0);
    // osDelay(500);
    
    // 2. 发送使能报文给所有电机（重要：MIT模式电机必须先使能才能接收控制指令）
    // uint8_t enable_cmd[8];
    // MOTOR_GetEnableFrame(enable_cmd);
    
    // fdcanx_send_data(&hfdcan1, zhen_id, enable_cmd, 8);
    // osDelay(10);
    // fdcanx_send_data(&hfdcan1, zhen_id, enable_cmd, 8);
    // osDelay(10);
    // fdcanx_send_data(&hfdcan1, zhen_id, enable_cmd, 8);
    // osDelay(10);
    // fdcanx_send_data(&hfdcan1, zhen_id, enable_cmd, 8);
    // osDelay(10);
    
    // fdcanx_send_data(&hfdcan2, zhen_id, enable_cmd, 8);
    // osDelay(10);
    // fdcanx_send_data(&hfdcan2, zhen_id, enable_cmd, 8);
    // osDelay(10);
    // fdcanx_send_data(&hfdcan2, zhen_id, enable_cmd, 8);
    // osDelay(500);

    // UI reset preset: all MIT targets start at zero.
    MOTOR_ResetTargets(&motorOBJ_1);
    MOTOR_ResetTargets(&motorOBJ_2);
    MOTOR_ResetTargets(&motorOBJ_3);
    MOTOR_ResetTargets(&motorOBJ_4);
    MOTOR_ResetTargets(&motorOBJ_5);
    MOTOR_ResetTargets(&motorOBJ_6);
    MOTOR_ResetTargets(&motorOBJ_7);

    /* Infinite loop */
    for(;;)
    {
        process_motor_state_requests();
        process_motor_register_requests();

        // 3. 动态计算控制数据 (例如：你可以给POS/I赋值来实现位置/力矩闭环控制)
        // 示例：这里依然保持阻尼模式 (KD=1.0f)，读取到的位置、速度、扭矩会自动在中断中通过 MOTOR_FeedbackParse 更新到 motorOBJ 结构体中。

        // 4. 打包并发送真正的 MIT 模式控制报文
        // uint8_t control_frame[8];

        // 运行在 FDCAN1 上的电机 1-4
        // MOTOR_GetControlFrame(&motorOBJ_1, control_frame);
        // fdcanx_send_data(&hfdcan1, zhen_id, control_frame, 8);
        // osDelay(2);
        
        // MOTOR_GetControlFrame(&motorOBJ_2, control_frame);
        // fdcanx_send_data(&hfdcan1, zhen_id, control_frame, 8);
        // osDelay(2);
        
        // MOTOR_GetControlFrame(&motorOBJ_3, control_frame);
        // fdcanx_send_data(&hfdcan1, zhen_id, control_frame, 8);
        // osDelay(2);
        
        // MOTOR_GetControlFrame(&motorOBJ_4, control_frame);
        // fdcanx_send_data(&hfdcan1, zhen_id, control_frame, 8);
        // osDelay(2);

        // // 运行在 FDCAN2 上的电机 5-7
        // MOTOR_GetControlFrame(&motorOBJ_5, control_frame);
        // fdcanx_send_data(&hfdcan2, zhen_id, control_frame, 8);
        // osDelay(2);
        
        // MOTOR_GetControlFrame(&motorOBJ_6, control_frame);
        // fdcanx_send_data(&hfdcan2, zhen_id, control_frame, 8);
        // osDelay(2);
        
        // MOTOR_GetControlFrame(&motorOBJ_7, control_frame);
        // fdcanx_send_data(&hfdcan2, zhen_id, control_frame, 8);
        
        // 完成本轮发送，并在下一次循环前保持10ms延时 (控制频率约 100Hz)
        osDelay(10);
    }
    /* USER CODE END FdcanTask_Entry */
}
