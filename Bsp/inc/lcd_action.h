#ifndef __LCD_ACTION_H__
#define __LCD_ACTION_H__

#include "main.h"

#define LCD_ADC_INDEX_VBUS      0U
#define LCD_ADC_INDEX_JOYSTICK  1U

/**
******************************************************************************
* @file    lcd_action.h
* @brief   This file contains all the function prototypes for
*          the lcd_action.c file
******************************************************************************
* @attention
*   LCD 操作系统界面设置
******************************************************************************
*/

void LCD_Action_Init(void);
void LCD_Action_Loop(void);

/* 通信任务在收到对应数据后调用，status: 0=失败，非0=成功。 */
void LCD_Action_RecordHeartbeat(uint8_t status);
void LCD_Action_RecordModelData(const uint8_t *data, uint16_t size, uint8_t status);
void LCD_Action_RecordCommandData(const uint8_t *data, uint16_t size, uint8_t status);

/* unix_seconds 为当前 UTC Unix 秒；未设置时界面显示“NOT SET”。 */
void LCD_Action_SetWorldTime(uint32_t unix_seconds);

/* 可选实测值接口；未调用时功率按 |转矩×角速度| 估算。 */
void LCD_Action_SetMotorPower(uint8_t motor_id, float power_w);
void LCD_Action_SetMotorSafety(uint8_t motor_id, uint8_t safe);

#endif /* __LCD_ACTION_H__ */
