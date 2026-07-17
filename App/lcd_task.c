#include "lcd_task.h"
#include "cmsis_os.h"
#include "lcd.h"
#include "pic.h"
#include "ws2812.h"
#include "lcd_action.h"
#include "adc.h"
#include <stdint.h>
#include <stdio.h>


float vbus = 0.02;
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
	(void)argument;
	HAL_ADCEx_Calibration_Start(&hadc1, ADC_CALIB_OFFSET, ADC_SINGLE_ENDED);
    // 确保 DMA 能够访问到的内存区域在 D1 RAM 中
	HAL_ADC_Start_DMA(&hadc1, (uint32_t *)adc_val, 2);	// 读取ADC按键键值

    LCD_Init();//LCD初始化
	LCD_Fill(0,0,LCD_W, LCD_H,BLACK);
    LCD_Action_Init();

    /* Infinite loop */
    for(;;)
    {
        // STM32H7 D-Cache 一致性维护：每次读取前同步 DMA 更新后的 ADC 数据。// 使用特定参数缓存前同步最新缓存
        SCB_InvalidateDCache_by_Addr((uint32_t *)adc_val, 32);
        // vbus = (adc_val[LCD_ADC_INDEX_VBUS] * 3.3f / 65535.0f) * 11.0f;

        LCD_Action_Loop();
        osDelay(5);
    }
    /* USER CODE END LcdTask_Entry */
}
