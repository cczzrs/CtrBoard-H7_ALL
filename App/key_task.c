#include "key_task.h"
#include "adc.h"
#include "cmsis_os.h"
#include "vofa.h"
#include "bsp_user_key.h"
#include "bsp_buzzer.h"
#include "ws2812.h"
#include "redis_task.h"
#include "lcd_action.h"

void KeyTask_Entry(void const * argument)
{
    /* USER CODE BEGIN KeyTask_Entry */
    BSP_Buzzer_Init();

    static uint8_t UserKey_State = 0U;

    /* Infinite loop */
    for(;;)
    {
        // key state changed
        if (UserKey_State != HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_15)) {
            UserKey_State = !UserKey_State;
            UserKey_State ? BSP_Buzzer_Off():BSP_Buzzer_On();
            XINTIAO_Record.status = UserKey_State;
            LCD_Action_RecordHeartbeat(UserKey_State);
        }
        // HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_15) == 1 ? BSP_Buzzer_Off():BSP_Buzzer_On();
        osDelay(10);
    }
    /* USER CODE END KeyTask_Entry */
}



