#include "zuihou_task.h"
#include "cmsis_os.h"
// #include "fdcan.h"
// #include "pic.h"
#include "ws2812.h"

/* 心跳亮、灭各持续 250 ms，因此一个完整闪烁周期为 500 ms。 */
#define HEARTBEAT_HALF_PERIOD_MS  1000U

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
    /* 当前任务不使用线程入口参数，显式转换可避免编译器未使用参数警告。 */
    (void)argument;

    /*
     * 先建立明确的初始状态：WS2812 熄灭、PC15 控制的 5V 输出关闭。
     * Mcu.Pin4=PC15-OSC32_OUT 在 MX_GPIO_Init() 中已经配置为推挽输出，无需重复初始化。
     */
    WS2812_Ctrl(1U, 1U, 1U);
    osDelay(HEARTBEAT_HALF_PERIOD_MS);
    osDelay(HEARTBEAT_HALF_PERIOD_MS);
    HAL_GPIO_WritePin(POWER_5V_GPIO_Port, POWER_5V_Pin, GPIO_PIN_SET);  // 板载 5V输出，红灯亮起
    // HAL_GPIO_WritePin(GPIOC, GPIO_PIN_15, GPIO_PIN_SET); // 板载 5V输出，红灯亮起
    /* 无限循环闪烁，用于证明 RTOS 调度、WS2812 和 PC15 5V 输出均在运行。 */
    for(;;)
    {
        /* PC15 输出高电平以开启 5V，同时将 WS2812 设置为绿色。 */
        // HAL_GPIO_WritePin(POWER_5V_GPIO_Port, POWER_5V_Pin, GPIO_PIN_SET);
        WS2812_Ctrl(0U, 1U, 0U);
        osDelay(HEARTBEAT_HALF_PERIOD_MS);

        /* 先熄灭 WS2812，再将 PC15 拉低关闭 5V 输出。 */
        WS2812_Ctrl(0U, 0U, 0U);
        // HAL_GPIO_WritePin(POWER_5V_GPIO_Port, POWER_5V_Pin, GPIO_PIN_RESET);
        osDelay(HEARTBEAT_HALF_PERIOD_MS);
    }
    /* USER CODE END ZuihouTask_Entry */
}


