#include "ws2812.h"

#define WS2812_LowLevel    0xC0     // 0码
#define WS2812_HighLevel   0xF0     // 1码

void WS2812_Ctrl(uint8_t r, uint8_t g, uint8_t b)
{
    uint8_t txbuf[24];
    uint8_t reset_buf[40] = {0};
    for (int i = 0; i < 8; i++)
    {
        txbuf[7-i]  = (((g>>i)&0x01) ? WS2812_HighLevel : WS2812_LowLevel)>>1;
        txbuf[15-i] = (((r>>i)&0x01) ? WS2812_HighLevel : WS2812_LowLevel)>>1;
        txbuf[23-i] = (((b>>i)&0x01) ? WS2812_HighLevel : WS2812_LowLevel)>>1;
    }
    
    // 确保SPI处于可发送状态，如果不处于READY，尝试重新初始化或者清除错误状态
    if (WS2812_SPI_UNIT.State == HAL_SPI_STATE_ERROR) {
        HAL_SPI_Init(&WS2812_SPI_UNIT);
    }
    
    // 发送颜色数据
    HAL_SPI_Transmit(&WS2812_SPI_UNIT, txbuf, 24, 100);
    
    // 一次性发送低电平复位信号（40字节的0），避免循环100次单字节发送的巨大HAL函数开销
    HAL_SPI_Transmit(&WS2812_SPI_UNIT, reset_buf, 40, 100);
}