#include "zuihou_task.h"
#include "cmsis_os.h"
// #include "fdcan.h"
// #include "pic.h"
#include "ws2812.h"

/* USER CODE BEGIN Header_ZuihouTask_Entry */
/**
* @brief Function implementing the ZuihouTask thread. 
        ## 最后执行任务 - LED 心跳 证明 rtos 系统调度正常
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_ZuihouTask_Entry */
void ZuihouTask_Entry(void const * argument)
{
    /* USER CODE BEGIN ZuihouTask_Entry */
    // Zuihou_Init(); // Zuihou初始化
    
    /* Infinite loop  LED 心跳 证明 rtos 系统调度正常 */
    for(;;)
    {
        /* 简单闪灯：先亮，再灭，周期 200ms */
        WS2812_Ctrl(0, 1, 0);   /* 亮绿灯 */
        osDelay(250);
        WS2812_Ctrl(0, 0, 0);    /* 熄灭 */
        osDelay(250);
    }
    /* USER CODE END ZuihouTask_Entry */
}



