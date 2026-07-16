#include "key_task.h"
#include "adc.h"
#include "cmsis_os.h"
#include "vofa.h"
#include "bsp_user_key.h"
#include "bsp_buzzer.h"
#include "ws2812.h"

void KeyTask_Entry(void const * argument)
{
    /* USER CODE BEGIN KeyTask_Entry */
    BSP_Buzzer_Init();
    WS2812_Ctrl(0, 10, 0);
    /* Infinite loop */
    for(;;)
    {
        if (BSP_UserKey_Detect() == BUTTON_PRESSED)
        {
            BSP_Buzzer_Toggle();
        }
        osDelay(10);
    }
    /* USER CODE END KeyTask_Entry */
}



