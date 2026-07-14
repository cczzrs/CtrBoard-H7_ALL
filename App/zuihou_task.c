#include "zuihou_task.h"
#include "cmsis_os.h"
// #include "fdcan.h"
// #include "pic.h"
#include "ws2812.h"

/* USER CODE BEGIN Header_ZuihouTask_Entry */
/**
* @brief Function implementing the ZuihouTask thread. 
        ## can通信系统模式设置 TODO
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_ZuihouTask_Entry */
void ZuihouTask_Entry(void const * argument)
{
    /* USER CODE BEGIN ZuihouTask_Entry */
    // Zuihou_Init(); // Zuihou初始化
    WS2812_Ctrl(10, 10, 10);
    
    /* Infinite loop */
    for(;;)
    {
        osDelay(10);
    }
    /* USER CODE END ZuihouTask_Entry */
}



