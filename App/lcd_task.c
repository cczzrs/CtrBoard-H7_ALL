#include "lcd_task.h"
#include "cmsis_os.h"
#include "lcd.h"
#include "pic.h"
#include "ws2812.h"
#include "lcd_action.h"
#include "adc.h"
#include <stdint.h>
#include <stdio.h>


float vbus = 0.01;
// 将 ADC 共享缓存放置在 D1 RAM 中，因为 DMA1/DMA2 无法访问 DTCMRAM
// 同时进行 32 字节对齐以满足 H7 的 Cache 行大小要求
volatile uint16_t adc_val[2] __attribute__((section(".ram_d1"))) __attribute__((aligned(32)));

/* USER CODE BEGIN Header_LcdTask_Entry */
/**
* @brief Function implementing the LcdTask thread. 
        ## LCD操作系统界面设置
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_LcdTask_Entry */
void LcdTask_Entry(void const * argument)
{
    /* USER CODE BEGIN LcdTask_Entry */
    // LCD_Action_Init(); // 初始化简洁高效的 LCD 操作小系统界面

	HAL_ADCEx_Calibration_Start(&hadc1, ADC_CALIB_OFFSET, ADC_SINGLE_ENDED);
    // 确保 DMA 能够访问到的内存区域在 D1 RAM 中
	HAL_ADC_Start_DMA(&hadc1, (uint32_t *)adc_val, 2);	// 读取ADC按键键值
	LCD_Init();//LCD初始化
	LCD_Fill(0,0,LCD_W, LCD_H,BLACK);	
    WS2812_Ctrl(10, 10, 10);

    static uint32_t last_time_refresh = 0;
    char time_buf[32];
    
    /* Infinite loop */
    for(;;)
    {
        // STM32H7 D-Cache 一致性维护：在 CPU 读取前，使 Cache 失效，强制从 RAM 读取 DMA 更新后的数据
        // 使用特定参数缓存前同步最新缓存
        // SCB_InvalidateDCache_by_Addr((uint32_t *)((uint32_t)adc_val & ~(31UL)), 32);

        vbus = (adc_val[0]*3.3f/65535)*11.0f;

        uint32_t now_ms = HAL_GetTick();
        if ((now_ms - last_time_refresh) >= 1000U) {
            last_time_refresh = now_ms;
            uint32_t seconds = now_ms / 1000U;
            uint32_t hours = seconds / 3600U;
            uint32_t minutes = (seconds % 3600U) / 60U;
            uint32_t secs = seconds % 60U;
            snprintf(time_buf, sizeof(time_buf), "T:%02lu:%02lu:%02lu",
                     (unsigned long)hours,
                     (unsigned long)minutes,
                     (unsigned long)secs);
            // LCD_Fill(60, 100, LCD_W - 20, 140, BLACK);
            LCD_ShowString(80, 100, (uint8_t *)time_buf, WHITE, BLACK, 24, 0);
        }

		LCD_ShowString(90, 72,(uint8_t *)"dmBot", BRRED, BLACK, 24, 0);
		// LCD_ShowChinese(84, 100, (uint8_t *)"达妙科技", WHITE, BLACK, 32, 0);
		LCD_DrawLine(10, 0, 10,  280,WHITE);
		LCD_DrawLine(270,0, 270, 280,WHITE);
		// LCD_ShowIntNum(50, 140, adc_val[0], 5, WHITE, BLACK, 32);
		LCD_ShowIntNum(80, 170, adc_val[1], 5, WHITE, BLACK, 32);
		// LCD_ShowPicture(180, 150, 80, 80, gImage_1);
        // LCD_Action_Loop(); // 循环处理摇杆交互并绘制 LCD 各页面内容
        osDelay(10);       // 50ms 刷新周期，保持按键灵敏度与顺滑显示的平衡
    }
    /* USER CODE END LcdTask_Entry */
}



