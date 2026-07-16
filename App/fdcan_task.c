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
    WS2812_Ctrl(10, 0, 0);
    osDelay(500);
    
    // 2. 发送使能报文给所有电机（重要：MIT模式电机必须先使能才能接收控制指令）
    uint8_t enable_cmd[8];
    MOTOR_GetEnableFrame(enable_cmd);
    
    fdcanx_send_data(&hfdcan1, motorOBJ_1.ESC_ID, enable_cmd, 8);
    osDelay(10);
    fdcanx_send_data(&hfdcan1, motorOBJ_2.ESC_ID, enable_cmd, 8);
    osDelay(10);
    fdcanx_send_data(&hfdcan1, motorOBJ_3.ESC_ID, enable_cmd, 8);
    osDelay(10);
    fdcanx_send_data(&hfdcan1, motorOBJ_4.ESC_ID, enable_cmd, 8);
    osDelay(10);
    
    fdcanx_send_data(&hfdcan2, motorOBJ_5.ESC_ID, enable_cmd, 8);
    osDelay(10);
    fdcanx_send_data(&hfdcan2, motorOBJ_6.ESC_ID, enable_cmd, 8);
    osDelay(10);
    fdcanx_send_data(&hfdcan2, motorOBJ_7.ESC_ID, enable_cmd, 8);
    osDelay(500);

    // 设置默认安全的 MIT 控制参数 (例如：纯力矩/电流控制模式，或阻尼模式)
    // 初始位置设为0，KP和KD设为0，相当于零力矩模式（可以用手轻松转动电机，并读取反馈位置）
    motorOBJ_1.POS = 0.0f; motorOBJ_1.SPED = 0.0f; motorOBJ_1.KP = 0.0f; motorOBJ_1.KD = 1.0f; motorOBJ_1.I = 0.0f;
    motorOBJ_2.POS = 0.0f; motorOBJ_2.SPED = 0.0f; motorOBJ_2.KP = 0.0f; motorOBJ_2.KD = 1.0f; motorOBJ_2.I = 0.0f;
    motorOBJ_3.POS = 0.0f; motorOBJ_3.SPED = 0.0f; motorOBJ_3.KP = 0.0f; motorOBJ_3.KD = 1.0f; motorOBJ_3.I = 0.0f;
    motorOBJ_4.POS = 0.0f; motorOBJ_4.SPED = 0.0f; motorOBJ_4.KP = 0.0f; motorOBJ_4.KD = 1.0f; motorOBJ_4.I = 0.0f;
    motorOBJ_5.POS = 0.0f; motorOBJ_5.SPED = 0.0f; motorOBJ_5.KP = 0.0f; motorOBJ_5.KD = 1.0f; motorOBJ_5.I = 0.0f;
    motorOBJ_6.POS = 0.0f; motorOBJ_6.SPED = 0.0f; motorOBJ_6.KP = 0.0f; motorOBJ_6.KD = 1.0f; motorOBJ_6.I = 0.0f;
    motorOBJ_7.POS = 0.0f; motorOBJ_7.SPED = 0.0f; motorOBJ_7.KP = 0.0f; motorOBJ_7.KD = 1.0f; motorOBJ_7.I = 0.0f;

    /* Infinite loop */
    for(;;)
    {
        // 绿灯指示运行中
        WS2812_Ctrl(0, 10, 0);

        // 3. 动态计算控制数据 (例如：你可以给POS/I赋值来实现位置/力矩闭环控制)
        // 示例：这里依然保持阻尼模式 (KD=1.0f)，读取到的位置、速度、扭矩会自动在中断中通过 MOTOR_FeedbackParse 更新到 motorOBJ 结构体中。

        // 4. 打包并发送真正的 MIT 模式控制报文
        uint8_t control_frame[8];

        // 运行在 FDCAN1 上的电机 1-4
        MOTOR_GetControlFrame(&motorOBJ_1, control_frame);
        fdcanx_send_data(&hfdcan1, motorOBJ_1.ESC_ID, control_frame, 8);
        osDelay(2);
        
        MOTOR_GetControlFrame(&motorOBJ_2, control_frame);
        fdcanx_send_data(&hfdcan1, motorOBJ_2.ESC_ID, control_frame, 8);
        osDelay(2);
        
        MOTOR_GetControlFrame(&motorOBJ_3, control_frame);
        fdcanx_send_data(&hfdcan1, motorOBJ_3.ESC_ID, control_frame, 8);
        osDelay(2);
        
        MOTOR_GetControlFrame(&motorOBJ_4, control_frame);
        fdcanx_send_data(&hfdcan1, motorOBJ_4.ESC_ID, control_frame, 8);
        osDelay(2);

        // 运行在 FDCAN2 上的电机 5-7
        MOTOR_GetControlFrame(&motorOBJ_5, control_frame);
        fdcanx_send_data(&hfdcan2, motorOBJ_5.ESC_ID, control_frame, 8);
        osDelay(2);
        
        MOTOR_GetControlFrame(&motorOBJ_6, control_frame);
        fdcanx_send_data(&hfdcan2, motorOBJ_6.ESC_ID, control_frame, 8);
        osDelay(2);
        
        MOTOR_GetControlFrame(&motorOBJ_7, control_frame);
        fdcanx_send_data(&hfdcan2, motorOBJ_7.ESC_ID, control_frame, 8);
        
        // 关灯，完成本轮发送，并在下一次循环前保持10ms延时 (控制频率约 100Hz)
        WS2812_Ctrl(0, 0, 0);
        osDelay(10);
    }
    /* USER CODE END FdcanTask_Entry */
}



