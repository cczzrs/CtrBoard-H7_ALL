/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    motor.c
  * @brief   
  ******************************************************************************
  * @attention
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "motor.h"
#include <string.h>

/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/*----------------------------------------------------------------------------*/
/* Configure motor                                                              */
/*----------------------------------------------------------------------------*/

/* USER CODE BEGIN 1 */

/* USER CODE END 1 */


/* USER CODE BEGIN 2 */

#ifndef NULL
#define NULL ((void *)0)
#endif

// MIT模式参数范围定义
#define P_MIN -12.5f
#define P_MAX 12.5f
#define V_MIN -30.0f
#define V_MAX 30.0f
#define KP_MIN 0.0f
#define KP_MAX 500.0f
#define KD_MIN 0.0f
#define KD_MAX 5.0f
#define T_MIN -28.0f
#define T_MAX 28.0f

static int float_to_uint(float x, float x_min, float x_max, int bits) {
    float span = x_max - x_min;
    float offset = x_min;
    if (x < x_min) x = x_min;
    else if (x > x_max) x = x_max;
    return (int)((x - offset) * ((float)((1 << bits) - 1)) / span);
}

static float uint_to_float(int x_int, float x_min, float x_max, int bits) {
    float span = x_max - x_min;
    float offset = x_min;
    return ((float)x_int) * span / ((float)((1 << bits) - 1)) + offset;
}

/**
  * init motor
    电机初始化参数 匹配 电机ID ESC_ID 
*/
void MOTOR_Init(motorOBJ *m, uint32 ESC_ID) {
    if (m) {
        m->ESC_ID = ESC_ID;
        m->MST_ID = 0;
        m->TIMEOUT = 0;
        m->CTRL_MODE = 0;
        m->VBus = 0.0f;
        m->xout = 0.0f;
        m->Xout_raw_d = 0;
        
        m->_state = 0;
        m->_id = ESC_ID;
        m->_pos = 0.0f;
        m->_vel = 0.0f;
        m->_tor = 0.0f;
        m->_temp_mos = 0.0f;
        m->_temp_rotor = 0.0f;

        m->POS = 0.0f;
        m->SPED = 0.0f;
        m->KP = 0.0f;
        m->KD = 0.0f;
        m->I = 0.0f;
        m->last_feedback_tick = 0U;
        m->last_tx_tick = 0U;
        memset(m->last_rx_frame, 0, sizeof(m->last_rx_frame));
        memset(m->last_tx_frame, 0, sizeof(m->last_tx_frame));
        m->last_rx_valid = 0U;
        m->last_tx_valid = 0U;
        m->telemetry_sequence = 0U;
    }
}

/** 
    生成控制报文 CAN数据帧 
 */
void MOTOR_GenerateControlFrame(float POS, float SPED, float KP, float KD, float I, uint8_t *tx_data) {
    if (tx_data == NULL) return;

    uint16_t p_int = float_to_uint(POS, P_MIN, P_MAX, 16);
    uint16_t v_int = float_to_uint(SPED, V_MIN, V_MAX, 12);
    uint16_t kp_int = float_to_uint(KP, KP_MIN, KP_MAX, 12);
    uint16_t kd_int = float_to_uint(KD, KD_MIN, KD_MAX, 12);
    uint16_t t_int = float_to_uint(I, T_MIN, T_MAX, 12);

    tx_data[0] = p_int >> 8;
    tx_data[1] = p_int & 0xFF;
    tx_data[2] = v_int >> 4;
    tx_data[3] = ((v_int & 0x0F) << 4) | (kp_int >> 8);
    tx_data[4] = kp_int & 0xFF;
    tx_data[5] = kd_int >> 4;
    tx_data[6] = ((kd_int & 0x0F) << 4) | (t_int >> 8);
    tx_data[7] = t_int & 0xFF;
}

/** 
    从 motorOBJ 生成控制报文 
 */
void MOTOR_GetControlFrame(motorOBJ *m, uint8_t *tx_data) {
    if (m == NULL || tx_data == NULL) return;
    MOTOR_GenerateControlFrame(m->POS, m->SPED, m->KP, m->KD, m->I, tx_data);
}

/**
    解析反馈报文 CAN数据帧
 */
void MOTOR_FeedbackParse(motorOBJ *m, uint8_t *rx_data) {
    if (m == NULL || rx_data == NULL) return;

    ++m->telemetry_sequence;

    m->_state = rx_data[0] >> 4;
    m->_id = rx_data[0] & 0x0F;

    uint16_t pos_raw = (rx_data[1] << 8) | rx_data[2];
    uint16_t vel_raw = (rx_data[3] << 4) | (rx_data[4] >> 4);
    uint16_t tor_raw = ((rx_data[4] & 0x0F) << 8) | rx_data[5];

    m->_pos = uint_to_float(pos_raw, P_MIN, P_MAX, 16);
    m->_vel = uint_to_float(vel_raw, V_MIN, V_MAX, 12);
    m->_tor = uint_to_float(tor_raw, T_MIN, T_MAX, 12);

    m->_temp_mos = (float)rx_data[6];
    m->_temp_rotor = (float)rx_data[7];
    ++m->telemetry_sequence;
}

void MOTOR_RecordTx(motorOBJ *m, const uint8_t *tx_data, uint32_t tick) {
    if (m == NULL || tx_data == NULL) return;
    ++m->telemetry_sequence;
    memcpy(m->last_tx_frame, tx_data, sizeof(m->last_tx_frame));
    m->last_tx_tick = tick;
    m->last_tx_valid = 1U;
    ++m->telemetry_sequence;
}

void MOTOR_RecordRx(motorOBJ *m, const uint8_t *rx_data, uint32_t tick) {
    if (m == NULL || rx_data == NULL) return;
    ++m->telemetry_sequence;
    memcpy(m->last_rx_frame, rx_data, sizeof(m->last_rx_frame));
    m->last_feedback_tick = tick;
    m->last_rx_valid = 1U;
    ++m->telemetry_sequence;
}

void MOTOR_GetSnapshot(const motorOBJ *m, motorSnapshot *snapshot) {
    if (m == NULL || snapshot == NULL) return;
    for (uint8_t attempt = 0U; attempt < 3U; ++attempt) {
        uint32_t before = m->telemetry_sequence;
        if (before & 1U) continue;
        snapshot->state = m->_state;
        snapshot->pos = m->_pos;
        snapshot->vel = m->_vel;
        snapshot->tor = m->_tor;
        snapshot->temp_mos = m->_temp_mos;
        snapshot->temp_rotor = m->_temp_rotor;
        snapshot->target_pos = m->POS;
        snapshot->target_sped = m->SPED;
        snapshot->kp = m->KP;
        snapshot->kd = m->KD;
        snapshot->current = m->I;
        snapshot->last_feedback_tick = m->last_feedback_tick;
        snapshot->last_tx_tick = m->last_tx_tick;
        memcpy(snapshot->last_rx_frame, m->last_rx_frame, sizeof(snapshot->last_rx_frame));
        memcpy(snapshot->last_tx_frame, m->last_tx_frame, sizeof(snapshot->last_tx_frame));
        snapshot->last_rx_valid = m->last_rx_valid;
        snapshot->last_tx_valid = m->last_tx_valid;
        if (before == m->telemetry_sequence) return;
    }
}

void MOTOR_ResetTargets(motorOBJ *m) {
    if (m == NULL) return;
    m->POS = 0.0f;
    m->SPED = 0.0f;
    m->KP = 0.0f;
    m->KD = 0.0f;
    m->I = 0.0f;
}

/**
    获取使能报文
 */
void MOTOR_GetEnableFrame(uint8_t *tx_data) {
    if (tx_data == NULL) return;
    tx_data[0] = 0xFF;
    tx_data[1] = 0xFF;
    tx_data[2] = 0xFF;
    tx_data[3] = 0xFF;
    tx_data[4] = 0xFF;
    tx_data[5] = 0xFF;
    tx_data[6] = 0xFF;
    tx_data[7] = 0xFC;
}

/**
    获取失能报文
 */
void MOTOR_GetDisableFrame(uint8_t *tx_data) {
    if (tx_data == NULL) return;
    tx_data[0] = 0xFF;
    tx_data[1] = 0xFF;
    tx_data[2] = 0xFF;
    tx_data[3] = 0xFF;
    tx_data[4] = 0xFF;
    tx_data[5] = 0xFF;
    tx_data[6] = 0xFF;
    tx_data[7] = 0xFD;
}

/* USER CODE END 2 */

