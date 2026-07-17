#include "lcd.h"
#include "lcdfont.h"

/* 高频 CS/DC 翻转直接写 BSRR，省去 HAL_GPIO_WritePin 的函数调用开销。 */
#undef LCD_CS_Clr
#undef LCD_CS_Set
#undef LCD_DC_Clr
#undef LCD_DC_Set
#define LCD_CS_Clr() (LCD_CS_GPIO_Port->BSRR = ((uint32_t)LCD_CS_Pin << 16U))
#define LCD_CS_Set() (LCD_CS_GPIO_Port->BSRR = (uint32_t)LCD_CS_Pin)
#define LCD_DC_Clr() (LCD_DC_GPIO_Port->BSRR = ((uint32_t)LCD_DC_Pin << 16U))
#define LCD_DC_Set() (LCD_DC_GPIO_Port->BSRR = (uint32_t)LCD_DC_Pin)

#define LCD_TX_BUFFER_BYTES  512U
#define LCD_TX_BUFFER_PIXELS (LCD_TX_BUFFER_BYTES / 2U)

/* LCD 由显示任务独占，复用静态发送缓冲区可避免频繁占用任务栈。 */
static uint8_t lcd_tx_buffer[LCD_TX_BUFFER_BYTES];

/* CS 已拉低时发送原始字节，硬件 SPI 自动拆分超过 HAL 长度上限的数据。 */
static void LCD_WriteRaw(const uint8_t *data, uint32_t length)
{
#if USE_ANALOG_SPI
	while(length-- > 0U)
	{
		uint8_t value = *data++;
		for(uint8_t bit = 0; bit < 8U; bit++)
		{
			LCD_SCLK_Clr();
			if((value & 0x80U) != 0U)
			{
				LCD_MOSI_Set();
			}
			else
			{
				LCD_MOSI_Clr();
			}
			LCD_SCLK_Set();
			value <<= 1;
		}
	}
#else
	while(length > 0U)
	{
		uint16_t chunk = (length > 0xFFFFU) ? 0xFFFFU : (uint16_t)length;
		HAL_SPI_Transmit(&hspi1, data, chunk, 0xFFFFU);
		data += chunk;
		length -= chunk;
	}
#endif
}

/* 一次片选内写入命令及其连续参数，初始化寄存器也使用此快速路径。 */
static void LCD_WriteCommandData(uint8_t command, const uint8_t *data, uint16_t length)
{
	LCD_CS_Clr();
	LCD_DC_Clr();
	LCD_WriteRaw(&command, 1U);
	if((data != NULL) && (length > 0U))
	{
		LCD_DC_Set();
		LCD_WriteRaw(data, length);
	}
	LCD_CS_Set();
	LCD_DC_Set();
}

/* 当前地址窗口内连续写入相同颜色。 */
static void LCD_WriteColorPixels(uint16_t color, uint32_t pixel_count)
{
	if(pixel_count == 0U)
	{
		return;
	}

	uint16_t block_pixels = (pixel_count > LCD_TX_BUFFER_PIXELS) ?
								LCD_TX_BUFFER_PIXELS : (uint16_t)pixel_count;
	uint8_t color_high = (uint8_t)(color >> 8);
	uint8_t color_low = (uint8_t)color;

	for(uint16_t i = 0; i < block_pixels; i++)
	{
		lcd_tx_buffer[i << 1] = color_high;
		lcd_tx_buffer[(i << 1) + 1U] = color_low;
	}

	LCD_CS_Clr();
	while(pixel_count > 0U)
	{
		uint16_t chunk_pixels = (pixel_count > block_pixels) ?
								 block_pixels : (uint16_t)pixel_count;
		LCD_WriteRaw(lcd_tx_buffer, (uint32_t)chunk_pixels << 1);
		pixel_count -= chunk_pixels;
	}
	LCD_CS_Set();
}

/**
************************************************************************
* @brief:      	LCD_Writ_Bus: LCD串行数据写入函数
* @param:      	dat - 要写入的串行数据
* @retval:     	void
* @details:    	将串行数据写入LCD， 根据使用的通信方式选择使用软件模拟SPI（USE_ANALOG_SPI宏定义为真）或硬件SPI。
*               - 当USE_ANALOG_SPI宏定义为真时，通过GPIO控制SCLK、MOSI和CS信号，循环将8位数据写入。
*               - 当USE_ANALOG_SPI宏定义为假时，通过HAL_SPI_Transmit函数使用硬件SPI传输1字节数据。
************************************************************************
**/
void LCD_Writ_Bus(uint8_t dat) 
{
	LCD_CS_Clr();
	LCD_WriteRaw(&dat, 1U);
	LCD_CS_Set();
}
/**
************************************************************************
* @brief:      	LCD_WR_DATA8: 向LCD写入8位数据
* @param:      	dat - 要写入的8位数据
* @retval:     	void
* @details:    	调用LCD_Writ_Bus函数将8位数据写入LCD。
************************************************************************
**/
void LCD_WR_DATA8(uint8_t dat)
{
	LCD_Writ_Bus(dat);
}
/**
************************************************************************
* @brief:      	LCD_WR_DATA: 向LCD写入16位数据
* @param:      	dat - 要写入的16位数据
* @retval:     	void
* @details:    	调用LCD_Writ_Bus函数将16位数据的高8位和低8位分别写入LCD。
************************************************************************
**/
void LCD_WR_DATA(uint16_t dat)
{
	uint8_t temp[2] = {(uint8_t)(dat >> 8), (uint8_t)dat};
	LCD_CS_Clr();
	LCD_WriteRaw(temp, sizeof(temp));
	LCD_CS_Set();
}
/**
************************************************************************
* @brief:      	LCD_WR_REG: 向LCD写入寄存器地址
* @param:      	dat - 要写入的寄存器地址
* @retval:     	void
* @details:    	通过调用LCD_Writ_Bus函数向LCD写入寄存器地址。
************************************************************************
**/
void LCD_WR_REG(uint8_t dat)
{
	LCD_WriteCommandData(dat, NULL, 0U);
}
/**
************************************************************************
* @brief:      	LCD_Address_Set: 设置LCD显示区域的地址范围
* @param:      	x1, y1, x2, y2 - 显示区域的左上角和右下角坐标
* @retval:     	void
* @details:    	根据屏幕方向通过调用LCD_WR_REG和LCD_WR_DATA函数，设置LCD的列地址和行地址，然后写入储存器进行显示。
************************************************************************
**/
void LCD_Address_Set(uint16_t x1,uint16_t y1,uint16_t x2,uint16_t y2)
{
#if (USE_HORIZONTAL == 0) || (USE_HORIZONTAL == 1)
	uint16_t column_start = x1;
	uint16_t column_end = x2;
	uint16_t row_start = y1 + 20U;
	uint16_t row_end = y2 + 20U;
#else
	uint16_t column_start = x1 + 20U;
	uint16_t column_end = x2 + 20U;
	uint16_t row_start = y1;
	uint16_t row_end = y2;
#endif
	uint8_t address_data[4];
	uint8_t command;

	/* 三条窗口命令共用一次 CS，只在命令/数据间切换 DC。 */
	LCD_CS_Clr();
	command = 0x2AU;
	LCD_DC_Clr();
	LCD_WriteRaw(&command, 1U);
	address_data[0] = (uint8_t)(column_start >> 8);
	address_data[1] = (uint8_t)column_start;
	address_data[2] = (uint8_t)(column_end >> 8);
	address_data[3] = (uint8_t)column_end;
	LCD_DC_Set();
	LCD_WriteRaw(address_data, sizeof(address_data));

	command = 0x2BU;
	LCD_DC_Clr();
	LCD_WriteRaw(&command, 1U);
	address_data[0] = (uint8_t)(row_start >> 8);
	address_data[1] = (uint8_t)row_start;
	address_data[2] = (uint8_t)(row_end >> 8);
	address_data[3] = (uint8_t)row_end;
	LCD_DC_Set();
	LCD_WriteRaw(address_data, sizeof(address_data));

	command = 0x2CU;
	LCD_DC_Clr();
	LCD_WriteRaw(&command, 1U);
	LCD_DC_Set();
	LCD_CS_Set();
}
/**
************************************************************************
* @brief:      	LCD_Fill: 在LCD指定区域填充指定颜色
* @param:      	xsta, ysta, xend, yend - 填充区域的左上角和右下角坐标
*              	color - 填充颜色
* @retval:     	void
* @details:    	通过调用LCD_Address_Set函数设置LCD显示区域的地址范围，然后在该范围内填充指定颜色。
************************************************************************
**/
void LCD_Fill(uint16_t xsta,uint16_t ysta,uint16_t xend,uint16_t yend,uint16_t color)
{
	if((xend <= xsta) || (yend <= ysta))
	{
		return;
	}

	uint32_t total_pixels = (uint32_t)(xend - xsta) * (uint32_t)(yend - ysta);
	LCD_Address_Set(xsta, ysta, xend - 1U, yend - 1U);
	LCD_WriteColorPixels(color, total_pixels);
}
/**
************************************************************************
* @brief:      	LCD_DrawPoint: 在LCD指定位置画点
* @param:      	x, y - 点的坐标
*              	color - 点的颜色
* @retval:     	void
* @details:    	通过调用LCD_Address_Set函数设置LCD显示区域的地址范围，然后在指定位置画点，颜色由color参数指定。
************************************************************************
**/
void LCD_DrawPoint(uint16_t x,uint16_t y,uint16_t color)
{
	LCD_Address_Set(x, y, x, y);
	LCD_WriteColorPixels(color, 1U);
} 
/**
************************************************************************
* @brief:      	LCD_DrawLine: 在LCD上画线
* @param:      	x1, y1 - 线的起始坐标
*              	x2, y2 - 线的结束坐标
*              	color - 线的颜色
* @retval:     	void
* @details:    	通过计算坐标增量，选择基本增量坐标轴，从起始坐标到结束坐标逐点画线，颜色由color参数指定。
************************************************************************
**/
void LCD_DrawLine(uint16_t x1,uint16_t y1,uint16_t x2,uint16_t y2,uint16_t color)
{
	/* 水平线和垂直线直接作为一个连续窗口写入。 */
	if(y1 == y2)
	{
		if(x1 > x2)
		{
			uint16_t temp = x1;
			x1 = x2;
			x2 = temp;
		}
		LCD_Fill(x1, y1, x2 + 1U, y1 + 1U, color);
		return;
	}
	if(x1 == x2)
	{
		if(y1 > y2)
		{
			uint16_t temp = y1;
			y1 = y2;
			y2 = temp;
		}
		LCD_Fill(x1, y1, x1 + 1U, y2 + 1U, color);
		return;
	}

	/* 非轴对齐直线使用无除法的 Bresenham 算法。 */
	int32_t current_x = x1;
	int32_t current_y = y1;
	int32_t dx = (x2 > x1) ? (int32_t)(x2 - x1) : (int32_t)(x1 - x2);
	int32_t sx = (x1 < x2) ? 1 : -1;
	int32_t dy = (y2 > y1) ? -(int32_t)(y2 - y1) : -(int32_t)(y1 - y2);
	int32_t sy = (y1 < y2) ? 1 : -1;
	int32_t error = dx + dy;

	for(;;)
	{
		LCD_DrawPoint((uint16_t)current_x, (uint16_t)current_y, color);
		if((current_x == x2) && (current_y == y2))
		{
			break;
		}

		int32_t error2 = error << 1;
		if(error2 >= dy)
		{
			error += dy;
			current_x += sx;
		}
		if(error2 <= dx)
		{
			error += dx;
			current_y += sy;
		}
	}
}
/**
************************************************************************
* @brief:      	LCD_DrawRectangle: 在LCD上画矩形
* @param:      	x1, y1 - 矩形的左上角坐标
*              	x2, y2 - 矩形的右下角坐标
*              	color - 矩形的颜色
* @retval:     	void
* @details:    	通过调用LCD_DrawLine函数画出矩形的四条边，颜色由color参数指定。
************************************************************************
**/
void LCD_DrawRectangle(uint16_t x1, uint16_t y1, uint16_t x2, uint16_t y2,uint16_t color)
{
	if(x1 > x2)
	{
		uint16_t temp = x1;
		x1 = x2;
		x2 = temp;
	}
	if(y1 > y2)
	{
		uint16_t temp = y1;
		y1 = y2;
		y2 = temp;
	}

	LCD_Fill(x1, y1, x2 + 1U, y1 + 1U, color);
	if(y2 != y1)
	{
		LCD_Fill(x1, y2, x2 + 1U, y2 + 1U, color);
	}
	if(y2 > (uint16_t)(y1 + 1U))
	{
		LCD_Fill(x1, y1 + 1U, x1 + 1U, y2, color);
		if(x2 != x1)
		{
			LCD_Fill(x2, y1 + 1U, x2 + 1U, y2, color);
		}
	}
}
/**
************************************************************************
* @brief:      	Draw_Circle: 在LCD上画圆
* @param:      	x0, y0 - 圆心坐标
*              	r - 圆的半径
*              	color - 圆的颜色
* @retval:     	void
* @details:    	使用中点画圆法，以圆心(x0, y0)为中心，半径为r，在LCD上画出圆，
*              	颜色由color参数指定。
************************************************************************
**/
void Draw_Circle(uint16_t x0,uint16_t y0,uint8_t r,uint16_t color)
{
	if(r == 0U)
	{
		LCD_DrawPoint(x0, y0, color);
		return;
	}

	int32_t x = 0;
	int32_t y = r;
	int32_t decision = 3 - ((int32_t)r << 1);

	while(x <= y)
	{
		if(x == 0)
		{
			LCD_DrawPoint(x0, (uint16_t)(y0 + y), color);
			LCD_DrawPoint(x0, (uint16_t)(y0 - y), color);
			LCD_DrawPoint((uint16_t)(x0 + y), y0, color);
			LCD_DrawPoint((uint16_t)(x0 - y), y0, color);
		}
		else if(x == y)
		{
			LCD_DrawPoint((uint16_t)(x0 + x), (uint16_t)(y0 + y), color);
			LCD_DrawPoint((uint16_t)(x0 - x), (uint16_t)(y0 + y), color);
			LCD_DrawPoint((uint16_t)(x0 + x), (uint16_t)(y0 - y), color);
			LCD_DrawPoint((uint16_t)(x0 - x), (uint16_t)(y0 - y), color);
		}
		else
		{
			LCD_DrawPoint((uint16_t)(x0 + x), (uint16_t)(y0 + y), color);
			LCD_DrawPoint((uint16_t)(x0 - x), (uint16_t)(y0 + y), color);
			LCD_DrawPoint((uint16_t)(x0 + x), (uint16_t)(y0 - y), color);
			LCD_DrawPoint((uint16_t)(x0 - x), (uint16_t)(y0 - y), color);
			LCD_DrawPoint((uint16_t)(x0 + y), (uint16_t)(y0 + x), color);
			LCD_DrawPoint((uint16_t)(x0 - y), (uint16_t)(y0 + x), color);
			LCD_DrawPoint((uint16_t)(x0 + y), (uint16_t)(y0 - x), color);
			LCD_DrawPoint((uint16_t)(x0 - y), (uint16_t)(y0 - x), color);
		}

		if(decision < 0)
		{
			decision += (x << 2) + 6;
		}
		else
		{
			decision += ((x - y) << 2) + 10;
			y--;
		}
		x++;
	}
}

/* 绘制 LSB-first、按行存储的单色字模，供中英文字符共用。 */
static void LCD_DrawBitmap(uint16_t x, uint16_t y, uint8_t width, uint8_t height,
						   const uint8_t *glyph, uint16_t fc, uint16_t bc, uint8_t mode)
{
	uint8_t bytes_per_row = (uint8_t)((width + 7U) >> 3);

	if(mode == 0U)
	{
		uint16_t buffered_pixels = 0;
		LCD_Address_Set(x, y, x + width - 1U, y + height - 1U);
		LCD_CS_Clr();

		for(uint8_t row = 0; row < height; row++)
		{
			const uint8_t *row_data = &glyph[(uint16_t)row * bytes_per_row];
			for(uint8_t col = 0; col < width; col++)
			{
				uint16_t color = (row_data[col >> 3] & (uint8_t)(1U << (col & 0x07U))) ? fc : bc;
				uint16_t offset = buffered_pixels << 1;
				lcd_tx_buffer[offset] = (uint8_t)(color >> 8);
				lcd_tx_buffer[offset + 1U] = (uint8_t)color;
				buffered_pixels++;

				if(buffered_pixels == LCD_TX_BUFFER_PIXELS)
				{
					LCD_WriteRaw(lcd_tx_buffer, LCD_TX_BUFFER_BYTES);
					buffered_pixels = 0;
				}
			}
		}

		if(buffered_pixels > 0U)
		{
			LCD_WriteRaw(lcd_tx_buffer, (uint32_t)buffered_pixels << 1);
		}
		LCD_CS_Set();
		return;
	}

	/* 透明叠加模式按行合并连续前景点，减少窗口设置次数。 */
	for(uint8_t row = 0; row < height; row++)
	{
		const uint8_t *row_data = &glyph[(uint16_t)row * bytes_per_row];
		uint8_t col = 0;
		while(col < width)
		{
			while((col < width) &&
				  ((row_data[col >> 3] & (uint8_t)(1U << (col & 0x07U))) == 0U))
			{
				col++;
			}
			uint8_t run_start = col;
			while((col < width) &&
				  ((row_data[col >> 3] & (uint8_t)(1U << (col & 0x07U))) != 0U))
			{
				col++;
			}
			if(run_start < col)
			{
				LCD_Address_Set(x + run_start, y + row, x + col - 1U, y + row);
				LCD_WriteColorPixels(fc, col - run_start);
			}
		}
	}
}

/* 四套中文字库结构均以 4 字节索引开头，返回匹配项的字模地址。 */
static const uint8_t *LCD_FindChineseGlyph(const void *table, uint16_t count,
											uint16_t entry_size, const uint8_t *text)
{
	const uint8_t *entry = (const uint8_t *)table;
	for(uint16_t i = 0; i < count; i++, entry += entry_size)
	{
		if((entry[0] == text[0]) && (entry[1] == text[1]))
		{
			return entry + 4U;
		}
	}
	return NULL;
}
/**
************************************************************************
* @brief:      	LCD_ShowChinese: 在LCD上显示汉字字符串
* @param:      	x, y - 起始坐标，显示汉字字符串的左上角坐标
*              	s - 要显示的汉字字符串，每个汉字占两个字节
*              	fc - 字体颜色
*              	bc - 背景颜色
*              	sizey - 汉字字体大小，支持12x12、16x16、24x24、32x32
*              	mode - 显示模式，1表示反色，0表示正常显示
* @retval:     	void
* @details:    	根据sizey选择字体大小，在LCD上显示汉字字符串，可以选择显示模式。
************************************************************************
**/
void LCD_ShowChinese(uint16_t x,uint16_t y,uint8_t *s,uint16_t fc,uint16_t bc,uint8_t sizey,uint8_t mode)
{
	void (*show_glyph)(uint16_t, uint16_t, uint8_t *, uint16_t, uint16_t, uint8_t, uint8_t);

	switch(sizey)
	{
		case 12: show_glyph = LCD_ShowChinese12x12; break;
		case 16: show_glyph = LCD_ShowChinese16x16; break;
		case 24: show_glyph = LCD_ShowChinese24x24; break;
		case 32: show_glyph = LCD_ShowChinese32x32; break;
		default: return;
	}

	while(*s!=0)
	{
		show_glyph(x, y, s, fc, bc, sizey, mode);
		s+=2;
		x+=sizey;
	}
}
/**
************************************************************************
* @brief:      	LCD_ShowChinese12x12: 在LCD上显示12x12汉字
* @param:      	x, y - 起始坐标，显示汉字的左上角坐标
*              	s - 要显示的汉字，每个汉字占两个字节
*              	fc - 字体颜色
*              	bc - 背景颜色
*              	sizey - 汉字字体大小，支持12x12
*              	mode - 显示模式，1表示反色，0表示正常显示
* @retval:     	void
* @details:    	在LCD上显示12x12汉字，可以选择显示模式。
************************************************************************
**/
void LCD_ShowChinese12x12(uint16_t x,uint16_t y,uint8_t *s,uint16_t fc,uint16_t bc,uint8_t sizey,uint8_t mode)
{
	(void)sizey;
	const uint8_t *glyph = LCD_FindChineseGlyph(tfont12,
		(uint16_t)(sizeof(tfont12) / sizeof(tfont12[0])), sizeof(tfont12[0]), s);
	if(glyph != NULL)
	{
		LCD_DrawBitmap(x, y, 12U, 12U, glyph, fc, bc, mode);
	}
} 
/**
************************************************************************
* @brief:      	LCD_ShowChinese16x16: 在LCD上显示16x16汉字
* @param:      	x, y - 起始坐标，显示汉字的左上角坐标
*              	s - 要显示的汉字，每个汉字占两个字节
*              	fc - 字体颜色
*              	bc - 背景颜色
*              	sizey - 汉字字体大小，支持16x16
*              	mode - 显示模式，1表示反色，0表示正常显示
* @retval:     	void
* @details:    	在LCD上显示16x16汉字，可以选择显示模式。
************************************************************************
**/
void LCD_ShowChinese16x16(uint16_t x,uint16_t y,uint8_t *s,uint16_t fc,uint16_t bc,uint8_t sizey,uint8_t mode)
{
	(void)sizey;
	const uint8_t *glyph = LCD_FindChineseGlyph(tfont16,
		(uint16_t)(sizeof(tfont16) / sizeof(tfont16[0])), sizeof(tfont16[0]), s);
	if(glyph != NULL)
	{
		LCD_DrawBitmap(x, y, 16U, 16U, glyph, fc, bc, mode);
	}
} 
/**
************************************************************************
* @brief:      	LCD_ShowChinese24x24: 在LCD上显示24x24汉字
* @param:      	x, y - 起始坐标，显示汉字的左上角坐标
*              	s - 要显示的汉字，每个汉字占两个字节
*              	fc - 字体颜色
*              	bc - 背景颜色
*              	sizey - 汉字字体大小，支持24x24
*              	mode - 显示模式，1表示反色，0表示正常显示
* @retval:     	void
* @details:    	在LCD上显示24x24汉字，可以选择显示模式。
************************************************************************
**/
void LCD_ShowChinese24x24(uint16_t x,uint16_t y,uint8_t *s,uint16_t fc,uint16_t bc,uint8_t sizey,uint8_t mode)
{
	(void)sizey;
	const uint8_t *glyph = LCD_FindChineseGlyph(tfont24,
		(uint16_t)(sizeof(tfont24) / sizeof(tfont24[0])), sizeof(tfont24[0]), s);
	if(glyph != NULL)
	{
		LCD_DrawBitmap(x, y, 24U, 24U, glyph, fc, bc, mode);
	}
} 
/**
************************************************************************
* @brief:      	LCD_ShowChinese32x32: 在LCD上显示32x32汉字
* @param:      	x, y - 起始坐标，显示汉字的左上角坐标
*              	s - 要显示的汉字，每个汉字占两个字节
*              	fc - 字体颜色
*              	bc - 背景颜色
*              	sizey - 汉字字体大小，支持32x32
*              	mode - 显示模式，1表示反色，0表示正常显示
* @retval:     	void
* @details:    	在LCD上显示32x32汉字，可以选择显示模式。
************************************************************************
**/
void LCD_ShowChinese32x32(uint16_t x,uint16_t y,uint8_t *s,uint16_t fc,uint16_t bc,uint8_t sizey,uint8_t mode)
{
	(void)sizey;
	const uint8_t *glyph = LCD_FindChineseGlyph(tfont32,
		(uint16_t)(sizeof(tfont32) / sizeof(tfont32[0])), sizeof(tfont32[0]), s);
	if(glyph != NULL)
	{
		LCD_DrawBitmap(x, y, 32U, 32U, glyph, fc, bc, mode);
	}
}
/**
************************************************************************
* @brief:      	LCD_ShowChar: 在LCD上显示单个字符
* @param:      	x, y - 起始坐标，显示字符的左上角坐标
*              	num - 要显示的字符的ASCII码值
*              	fc - 字体颜色
*              	bc - 背景颜色
*              	sizey - 字体大小，支持12x6, 16x8, 24x12, 32x16
*              	mode - 显示模式，1表示反色，0表示正常显示
* @retval:     	void
* @details:    	在LCD上显示单个字符，可以选择显示模式和不同的字体大小。
************************************************************************
**/
static uint8_t LCD_GetAsciiFont(uint8_t sizey, const uint8_t **font_base,
								uint8_t *width, uint8_t *glyph_bytes)
{
	switch(sizey)
	{
		case 12:
			*font_base = &ascii_1206[0][0];
			*width = 6U;
			*glyph_bytes = sizeof(ascii_1206[0]);
			return 1U;
		case 16:
			*font_base = &ascii_1608[0][0];
			*width = 8U;
			*glyph_bytes = sizeof(ascii_1608[0]);
			return 1U;
		case 24:
			*font_base = &ascii_2412[0][0];
			*width = 12U;
			*glyph_bytes = sizeof(ascii_2412[0]);
			return 1U;
		case 32:
			*font_base = &ascii_3216[0][0];
			*width = 16U;
			*glyph_bytes = sizeof(ascii_3216[0]);
			return 1U;
		default:
			return 0U;
	}
}

void LCD_ShowChar(uint16_t x,uint16_t y,uint8_t num,uint16_t fc,uint16_t bc,uint8_t sizey,uint8_t mode)
{
	const uint8_t *font_base;
	uint8_t width;
	uint8_t glyph_bytes;

	if(LCD_GetAsciiFont(sizey, &font_base, &width, &glyph_bytes) == 0U)
	{
		return;
	}
	if((num < ' ') || (num > '~'))
	{
		num = '?';
	}

	const uint8_t *glyph = font_base + (uint16_t)(num - ' ') * glyph_bytes;
	LCD_DrawBitmap(x, y, width, sizey, glyph, fc, bc, mode);
}
/**
************************************************************************
* @brief:      	LCD_ShowString: 在LCD上显示字符串
* @param:      	x, y - 起始坐标，显示字符串的左上角坐标
*              	p - 要显示的字符串，以'\0'结尾
*              	fc - 字体颜色
*              	bc - 背景颜色
*              	sizey - 字体大小，支持12x6, 16x8, 24x12, 32x16
*              	mode - 显示模式，1表示反色，0表示正常显示
* @retval:     	void
* @details:    	在LCD上显示字符串，可以选择显示模式和不同的字体大小。
************************************************************************
**/
void LCD_ShowString(uint16_t x,uint16_t y,const uint8_t *p,uint16_t fc,uint16_t bc,uint8_t sizey,uint8_t mode)
{
	const uint8_t *font_base;
	uint8_t width;
	uint8_t glyph_bytes;

	if((p == NULL) ||
	   (LCD_GetAsciiFont(sizey, &font_base, &width, &glyph_bytes) == 0U))
	{
		return;
	}

	/* 透明模式仍逐字符处理，普通模式将整串字符合并成一个显示窗口。 */
	if(mode != 0U)
	{
		while(*p != '\0')
		{
			LCD_ShowChar(x, y, *p++, fc, bc, sizey, mode);
			x += width;
		}
		return;
	}

	uint16_t character_count = 0;
	while(p[character_count] != '\0')
	{
		character_count++;
	}
	if(character_count == 0U)
	{
		return;
	}

	uint8_t bytes_per_row = (uint8_t)((width + 7U) >> 3);
	uint16_t buffered_pixels = 0;
	uint32_t total_width = (uint32_t)character_count * width;
	LCD_Address_Set(x, y, (uint16_t)(x + total_width - 1U), y + sizey - 1U);
	LCD_CS_Clr();

	for(uint8_t row = 0; row < sizey; row++)
	{
		for(uint16_t index = 0; index < character_count; index++)
		{
			uint8_t character = p[index];
			if((character < ' ') || (character > '~'))
			{
				character = '?';
			}
			const uint8_t *glyph = font_base +
				(uint16_t)(character - ' ') * glyph_bytes + (uint16_t)row * bytes_per_row;

			for(uint8_t col = 0; col < width; col++)
			{
				uint16_t color = (glyph[col >> 3] & (uint8_t)(1U << (col & 0x07U))) ? fc : bc;
				uint16_t offset = buffered_pixels << 1;
				lcd_tx_buffer[offset] = (uint8_t)(color >> 8);
				lcd_tx_buffer[offset + 1U] = (uint8_t)color;
				buffered_pixels++;

				if(buffered_pixels == LCD_TX_BUFFER_PIXELS)
				{
					LCD_WriteRaw(lcd_tx_buffer, LCD_TX_BUFFER_BYTES);
					buffered_pixels = 0;
				}
			}
		}
	}

	if(buffered_pixels > 0U)
	{
		LCD_WriteRaw(lcd_tx_buffer, (uint32_t)buffered_pixels << 1);
	}
	LCD_CS_Set();
}
/**
************************************************************************
* @brief:      	mypow: 计算m的n次方
* @param:      	m - 底数
*              	n - 指数
* @retval:     	uint32_t - m的n次方
* @details:    	计算m的n次方，返回结果。
************************************************************************
**/
uint32_t mypow(uint8_t m,uint8_t n)
{
	uint32_t result = 1U;
	uint32_t base = m;
	while(n > 0U)
	{
		if((n & 1U) != 0U)
		{
			result *= base;
		}
		n >>= 1;
		if(n > 0U)
		{
			base *= base;
		}
	}
	return result;
}
/**
************************************************************************
* @brief:      	LCD_ShowIntNum: 在LCD上显示整数数字
* @param:      	x - x坐标
*              	y - y坐标
*              	num - 要显示的整数
*              	len - 数字显示的位数
*              	fc - 字体颜色
*              	bc - 背景颜色
*              	sizey - 字体大小
* @retval:     	void
* @details:    	在LCD上显示整数数字，支持设置显示的位数、字体颜色、背景颜色和字体大小。
************************************************************************
**/
void LCD_ShowIntNum(uint16_t x,uint16_t y,uint16_t num,uint8_t len,uint16_t fc,uint16_t bc,uint8_t sizey)
{
	if(len == 0U)
	{
		return;
	}

	uint8_t text[(uint16_t)len + 1U];
	uint16_t remaining = num;
	for(uint16_t i = len; i > 0U; i--)
	{
		text[i - 1U] = (uint8_t)('0' + (remaining % 10U));
		remaining /= 10U;
	}

	/* 与原接口一致：高位零显示为空格，最低位始终显示。 */
	for(uint8_t i = 0; i + 1U < len; i++)
	{
		if(text[i] == '0')
		{
			text[i] = ' ';
		}
		else
		{
			break;
		}
	}
	text[len] = '\0';
	LCD_ShowString(x, y, text, fc, bc, sizey, 0U);
} 

/* 浮点显示共用定点转换，避免每一位重复求幂和清屏。 */
static void LCD_ShowFloatCommon(uint16_t x, uint16_t y, float num, uint8_t len,
								uint8_t decimal, uint16_t fc, uint16_t bc,
								uint8_t sizey, uint8_t show_sign)
{
	uint16_t digit_count = (uint16_t)len + decimal;
	uint16_t text_length = digit_count + ((decimal > 0U) ? 1U : 0U) + show_sign;
	if(text_length == 0U)
	{
		return;
	}

	uint8_t text[text_length + 1U];
	uint16_t write_index = 0;
	uint8_t negative = (num < 0.0f) ? 1U : 0U;
	float magnitude = negative ? -num : num;
	uint32_t scale = mypow(10U, decimal);
	uint32_t scaled_value = (uint32_t)(magnitude * (float)scale);

	if(show_sign != 0U)
	{
		text[write_index++] = negative ? '-' : ' ';
	}

	uint8_t digits[digit_count > 0U ? digit_count : 1U];
	for(uint16_t i = digit_count; i > 0U; i--)
	{
		digits[i - 1U] = (uint8_t)('0' + (scaled_value % 10U));
		scaled_value /= 10U;
	}

	for(uint16_t i = 0; i < digit_count; i++)
	{
		if((decimal > 0U) && (i == len))
		{
			text[write_index++] = '.';
		}
		text[write_index++] = digits[i];
	}
	if((decimal > 0U) && (digit_count == 0U))
	{
		text[write_index++] = '.';
	}
	text[write_index] = '\0';

	LCD_ShowString(x, y, text, fc, bc, sizey, 0U);
}
/**
************************************************************************
* @brief:      	LCD_ShowFloatNum: 在LCD上显示格式化的浮点数，支持负数
* @param:      	x - x坐标
*              	y - y坐标
*              	num - 要显示的浮点数
*              	len - 整数位数
*              	decimal - 小数位数
*              	fc - 字的颜色
*              	bc - 背景颜色
*              	sizey - 字体大小
* @retval:     	void
* @details:    	在LCD上显示格式化的浮点数，支持设置整数位数、小数位数、字体颜色、背景颜色和字体大小。
************************************************************************
**/
void LCD_ShowFloatNum(uint16_t x, uint16_t y, float num, uint8_t len, uint8_t decimal, uint16_t fc, uint16_t bc, uint8_t sizey)
{
	LCD_ShowFloatCommon(x, y, num, len, decimal, fc, bc, sizey, 1U);
}
/**
************************************************************************
* @brief:      	LCD_ShowFloatNum1: 在LCD上显示格式化的浮点数，不支持负数
* @param:      	x - x坐标
*              	y - y坐标
*              	num - 要显示的浮点数
*              	len - 整数位数
*              	decimal - 小数位数
*              	fc - 字的颜色
*              	bc - 背景颜色
*              	sizey - 字体大小
* @retval:     	void
* @details:    	在LCD上显示格式化的浮点数，支持设置整数位数、小数位数、字体颜色、背景颜色和字体大小。
************************************************************************
**/
void LCD_ShowFloatNum1(uint16_t x, uint16_t y, float num, uint8_t len, uint8_t decimal, uint16_t fc, uint16_t bc, uint8_t sizey)
{
	LCD_ShowFloatCommon(x, y, num, len, decimal, fc, bc, sizey, 0U);
}
/**
************************************************************************
* @brief:      	LCD_ShowPicture: 在LCD上显示图片
* @param:      	x - 起始x坐标
*              	y - 起始y坐标
*              	length - 图片长度
*              	width - 图片宽度
*              	pic - 指向图片数据的指针，图片数据以RGB565格式存储，高位在前(MSB First)
* @retval:     	void
* @details:    	在LCD上显示指定位置的图片，图片数据以RGB565格式存储，高位在前(MSB First)。
************************************************************************
**/
void LCD_ShowPicture(uint16_t x,uint16_t y,uint16_t length,uint16_t width,const uint8_t pic[])
{
	if((pic == NULL) || (length == 0U) || (width == 0U))
	{
		return;
	}

	uint32_t byte_count = (uint32_t)length * width * 2U;
	LCD_Address_Set(x, y, x + length - 1U, y + width - 1U);
	LCD_CS_Clr();
	LCD_WriteRaw(pic, byte_count);
	LCD_CS_Set();
}
/**
************************************************************************
* @brief:      	LCD_Init: LCD初始化函数
* @param:      	void
* @details:    	执行LCD的初始化过程，包括复位、背光控制、寄存器配置等
* @retval:     	void
************************************************************************
**/
void LCD_Init(void)
{
	static const uint8_t data_b2[] = {0x0CU, 0x0CU, 0x00U, 0x33U, 0x33U};
	static const uint8_t data_d0[] = {0xA4U, 0xA1U};
	static const uint8_t gamma_positive[] = {
		0xD0U, 0x08U, 0x0EU, 0x09U, 0x09U, 0x05U, 0x31U,
		0x33U, 0x48U, 0x17U, 0x14U, 0x15U, 0x31U, 0x34U
	};
	static const uint8_t gamma_negative[] = {
		0xD0U, 0x08U, 0x0EU, 0x09U, 0x09U, 0x15U, 0x31U,
		0x33U, 0x48U, 0x17U, 0x14U, 0x15U, 0x31U, 0x34U
	};
#if USE_HORIZONTAL == 0
	static const uint8_t madctl = 0x00U;
#elif USE_HORIZONTAL == 1
	static const uint8_t madctl = 0xC0U;
#elif USE_HORIZONTAL == 2
	static const uint8_t madctl = 0x70U;
#else
	static const uint8_t madctl = 0xA0U;
#endif
	static const uint8_t pixel_format = 0x05U;
	static const uint8_t data_b7 = 0x35U;
	static const uint8_t data_bb = 0x32U;
	static const uint8_t data_c2 = 0x01U;
	static const uint8_t data_c3 = 0x15U;
	static const uint8_t data_c4 = 0x20U;
	static const uint8_t data_c6 = 0x0FU;

	LCD_RES_Clr();
	HAL_Delay(100);
	LCD_RES_Set();
	HAL_Delay(100);

	LCD_BLK_Set();
	HAL_Delay(100);

	LCD_WriteCommandData(0x11U, NULL, 0U); /* Sleep Out */
	HAL_Delay(120);
	LCD_WriteCommandData(0x36U, &madctl, 1U);
	LCD_WriteCommandData(0x3AU, &pixel_format, 1U);
	LCD_WriteCommandData(0xB2U, data_b2, sizeof(data_b2));
	LCD_WriteCommandData(0xB7U, &data_b7, 1U);
	LCD_WriteCommandData(0xBBU, &data_bb, 1U);
	LCD_WriteCommandData(0xC2U, &data_c2, 1U);
	LCD_WriteCommandData(0xC3U, &data_c3, 1U);
	LCD_WriteCommandData(0xC4U, &data_c4, 1U);
	LCD_WriteCommandData(0xC6U, &data_c6, 1U);
	LCD_WriteCommandData(0xD0U, data_d0, sizeof(data_d0));
	LCD_WriteCommandData(0xE0U, gamma_positive, sizeof(gamma_positive));
	LCD_WriteCommandData(0xE1U, gamma_negative, sizeof(gamma_negative));
	LCD_WriteCommandData(0x21U, NULL, 0U); /* Display Inversion On */
	LCD_WriteCommandData(0x29U, NULL, 0U); /* Display On */
}
