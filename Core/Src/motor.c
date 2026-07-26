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
#include "main.h"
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

/* 电机对象只由本模块持有，其他模块统一按逻辑 ID 访问。 */
static motorOBJ motor_objects[MOTOR_COUNT];

/*
 * 电机寄存器的唯一共享数据集。
 * 发送任务、协议验证和 LCD 页面都使用该表，禁止在其他文件重复维护 RID 数组。
 */
const MotorRegisterDefinition g_motor_register_definitions[] = {
    // {0x0AU, "控制模式", MOTOR_REGISTER_VALUE_UINT32, MOTOR_REG_VALID_CTRL_MODE},
    // {0x3CU, "电源电压",      MOTOR_REGISTER_VALUE_FLOAT32, MOTOR_REG_VALID_VBUS},
    // {0x51U, "输出轴位置",      MOTOR_REGISTER_VALUE_FLOAT32, MOTOR_REG_VALID_XOUT},
    // {0x3D, "TMOS温度",   MOTOR_REGISTER_VALUE_FLOAT32, MOTOR_REG_VALID_TMOS},

    // {0x0AU, "CTRL_MODE", MOTOR_REGISTER_VALUE_UINT32, MOTOR_REG_VALID_CTRL_MODE},
    // {0x3CU, "VBUS",      MOTOR_REGISTER_VALUE_FLOAT32, MOTOR_REG_VALID_VBUS},
    // {0x51U, "XOUT_ZWZ",      MOTOR_REGISTER_VALUE_FLOAT32, MOTOR_REG_VALID_XOUT},
    // {0x3D, "TMOS°C",   MOTOR_REGISTER_VALUE_FLOAT32, MOTOR_REG_VALID_TMOS},
    // {0x53U, "XOUT_RAW",  MOTOR_REGISTER_VALUE_UINT32, MOTOR_REG_VALID_XOUT_RAW}

    {0x07U, "MST_ID",    MOTOR_REGISTER_VALUE_UINT32, MOTOR_REG_VALID_MST_ID},
    {0x08U, "ESC_ID",    MOTOR_REGISTER_VALUE_UINT32, MOTOR_REG_VALID_ESC_ID},
    {0x09U, "TIMEOUT",   MOTOR_REGISTER_VALUE_UINT32, MOTOR_REG_VALID_TMOS},
    {0x0AU, "CTRL_MODE", MOTOR_REGISTER_VALUE_UINT32, MOTOR_REG_VALID_CTRL_MODE},
    {0x3CU, "VBUS",      MOTOR_REGISTER_VALUE_FLOAT32, MOTOR_REG_VALID_VBUS},
    {0x51U, "XOUT_ZWZ",      MOTOR_REGISTER_VALUE_FLOAT32, MOTOR_REG_VALID_XOUT},
    {0x3EU, "T_CELoC",   MOTOR_REGISTER_VALUE_FLOAT32, MOTOR_REG_VALID_XOUT_RAW}
};

/* 数量由共享表自动计算，添加定义后无需再手工修改循环上限。 */
const uint8_t g_motor_register_definition_count =
    (uint8_t)(sizeof(g_motor_register_definitions) / sizeof(g_motor_register_definitions[0]));

/**
 * @brief 按 RID 查找共享寄存器定义。
 * @return 找到时返回只读定义指针，RID 不受支持时返回 NULL。
 */
const MotorRegisterDefinition *MOTOR_FindRegisterDefinition(uint8_t rid) {
    for (uint8_t index = 0U; index < g_motor_register_definition_count; ++index) {
        if (g_motor_register_definitions[index].rid == rid) {
            return &g_motor_register_definitions[index];
        }
    }
    return NULL;
}

/**
 * @brief 验证 RID 是否存在于全局共享寄存器数据集中。
 */
bool MOTOR_IsRegisterRidValid(uint8_t rid) {
    return MOTOR_FindRegisterDefinition(rid) != NULL;
}

/* 将连续四个小端字节安全组合为 uint32_t。 */
static uint32_t read_u32_le(const uint8_t *data) {
    return ((uint32_t)data[0]) |
           ((uint32_t)data[1] << 8U) |
           ((uint32_t)data[2] << 16U) |
           ((uint32_t)data[3] << 24U);
}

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
        m->MST_ID = MOTOR_REGISTER_RECEIVE_FRAME_ID;
        m->TIMEOUT = 5;
        m->CTRL_MODE = 0;
        m->VBus = 0.0f;
        m->xout = 0.0f;
        m->Xout_raw_d = 0.0f;
        m->registers.ESC_ID = m->ESC_ID;
        m->registers.MST_ID = m->MST_ID;

        m->count = 0.0f;
        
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

/** @brief 按实际 ESC_ID 查找电机对象。 */
motorOBJ *motor_by_id(uint32_t id) {
    for (uint8_t i = 0; i < MOTOR_COUNT; ++i) {
        if (id == motor_objects[i].ESC_ID) {
            return &motor_objects[i];
        }
    }
    return NULL;
}

/** @brief 按 0~6 的对象数组下标返回电机对象。 */
motorOBJ *motor_by_i(uint8_t i) {
    if (i >= MOTOR_COUNT) return NULL;
    return &motor_objects[i];
}


/** @brief 依次初始化全部电机对象，设置每个电机 ESC_ID 。 */
void MOTOR_InitAll(void) {
    // MOTOR_COUNT
    MOTOR_Init(motor_by_i(0), 0x01U);
    MOTOR_Init(motor_by_i(1), 0x02U);
    MOTOR_Init(motor_by_i(2), 0x03U);
    MOTOR_Init(motor_by_i(3), 0x04U);
    MOTOR_Init(motor_by_i(4), 0x05U);
    MOTOR_Init(motor_by_i(5), 0x06U);
    MOTOR_Init(motor_by_i(6), 0x07U);
    // MOTOR_Init(motor_by_id(7), 0x08);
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
 * @brief 将 MIT 控制参数打包为完整 CAN 帧。
 * @param command 五个 MIT 物理控制量。
 * @param frame 输出的 Identifier、DLC 和 D0~D7。
 * @param identifier 目标电机接收 ID。
 */
void MOTOR_BuildMitControlFrame(const MotorMitCommand *command, MotorCanFrame *frame, uint16_t identifier) {
    if (command == NULL || frame == NULL) return;
    frame->identifier = identifier;
    frame->dlc = MOTOR_CAN_DATA_LENGTH;
    MOTOR_GenerateControlFrame(command->pos, command->sped, command->kp,
                               command->kd, command->current, frame->data);
}

/**
 * @brief 构造寄存器读取请求。
 * @details D0/D1 为电机 ID（小端），D2 为 0x33，D3 为 RID，D4~D7 清零。
 */
bool MOTOR_BuildRegisterReadFrame(uint32_t motor_id, uint8_t rid, MotorCanFrame *frame) {
    if (frame == NULL || !MOTOR_IsRegisterRidValid(rid)) return false;
    frame->identifier = MOTOR_REGISTER_SEND_FRAME_ID;
    frame->dlc = MOTOR_CAN_DATA_LENGTH;
    frame->data[0] = (uint8_t)(motor_id & 0xFFU);
    frame->data[1] = (uint8_t)((motor_id >> 8U) & 0xFFU);
    frame->data[2] = MOTOR_REGISTER_READ_COMMAND;
    frame->data[3] = rid;
    memset(&frame->data[4], 0, 4U);
    return true;
}

/**
 * @brief 校验并解析寄存器响应帧。
 * @details Identifier 必须为寄存器固定帧 ID 0x7FF；目标电机 ID 从 D0/D1 读取。
 */
bool MOTOR_ParseRegisterFrame(const MotorCanFrame *frame, MotorRegisterFrame *register_frame) {
    if (frame == NULL || register_frame == NULL || frame->dlc != MOTOR_CAN_DATA_LENGTH) return false;
    if (frame->identifier != MOTOR_REGISTER_RECEIVE_FRAME_ID || frame->data[2] != MOTOR_REGISTER_READ_COMMAND ||
        !MOTOR_IsRegisterRidValid(frame->data[3])) return false;
    register_frame->motor_id = (uint16_t)frame->data[0] | ((uint16_t)frame->data[1] << 8U);;
    register_frame->command = frame->data[2];
    register_frame->rid = frame->data[3];
    register_frame->raw_value = read_u32_le(&frame->data[4]);
    return true;
}

/** 
    反馈报文     MST_ID 
    11 98 D3 7F F7 FF 22 21 // 反馈数据

    D0[7:4]     ERR 
    D0[3:0]     ID 
    D1          POS[15:8] 
    D2          POS[7:0] 
    D3          VEL[11:4]
    D4[7:4]     VEL[3:0] 
    D4[3:0]     T[11:8] 
    D5          T[7:0] 
    D6          T_MOS 
    D7          T_Rotor

    ID 表示控制器的ID，取CAN_ID的低8位
    ERR表示状态，对应状态类型为：
                            0——失能；1——使能；2——电机侧未识别；
                            3——输出轴未识别；5——读取编码器错误；
                            7——读取编码器错误；8——超压；9——欠压；
                            A——过电流；B——MOS过温；E——过载；
                            C——电机线圈过温；D——通讯丢失；
    POS 表示电机的位置信息，单位rad
    VEL表示电机的速度信息，单位rad/s
    T 表示电机的扭矩信息，单位N-m
    T_MOS表示驱动上MOS的平均温度，单位℃
    T_Rotor 表示电机内部线圈的平均温度，单位℃
    位置、速度和扭矩采用线性映射的关系将浮点型数据转换成有符号的定点数据，
    其中位置采用16位数据，速度和扭矩均使用12位。
    
  */
/**
 * @brief 将 MIT 定点反馈解析为带单位的状态数据。
 * @return 帧长度和电机 ID 均合法时返回 true。
 */
bool MOTOR_ParseMitFeedback(const MotorCanFrame *frame, MotorMitFeedback *feedback) {
    if (frame == NULL || feedback == NULL || frame->dlc != MOTOR_CAN_DATA_LENGTH) return false;
    uint8_t id = frame->data[0] & 0x0FU;
    if (id < 1U || id > 7U) return false;
    uint16_t pos_raw = ((uint16_t)frame->data[1] << 8U) | frame->data[2];
    uint16_t vel_raw = ((uint16_t)frame->data[3] << 4U) | (frame->data[4] >> 4U);
    uint16_t tor_raw = ((uint16_t)(frame->data[4] & 0x0FU) << 8U) | frame->data[5];

    feedback->state = frame->data[0] >> 4U;
    feedback->id = id;
    feedback->pos = uint_to_float(pos_raw, P_MIN, P_MAX, 16);
    feedback->vel = uint_to_float(vel_raw, V_MIN, V_MAX, 12);
    feedback->tor = uint_to_float(tor_raw, T_MIN, T_MAX, 12);
    feedback->temp_mos = (float)frame->data[6];
    feedback->temp_rotor = (float)frame->data[7];
    return true;
}

/** 
    从 motorOBJ 生成控制报文 
 */
void MOTOR_GetControlFrame(motorOBJ *m, uint8_t *tx_data) {
    if (m == NULL || tx_data == NULL) return;
    MotorMitCommand command = {m->POS, m->SPED, m->KP, m->KD, m->I};
    MotorCanFrame frame;
    MOTOR_BuildMitControlFrame(&command, &frame, (uint16_t)m->ESC_ID);
    memcpy(tx_data, frame.data, MOTOR_CAN_DATA_LENGTH);
}

/**
    解析反馈报文 CAN数据帧
 */
void MOTOR_FeedbackParse(motorOBJ *m, MotorMitFeedback feedback) {
    ++m->telemetry_sequence;
    m->_state = feedback.state;
    m->_id = feedback.id;
    m->_pos = feedback.pos;
    m->_vel = feedback.vel;
    m->_tor = feedback.tor;
    m->_temp_mos = feedback.temp_mos;
    m->_temp_rotor = feedback.temp_rotor;
    ++m->telemetry_sequence;
}

/**
 * @brief 按 RID 更新电机寄存器缓存和原有兼容字段。
 * @details 浮点寄存器通过 memcpy 解释位模式，避免违反严格别名规则。
 */
bool MOTOR_ApplyRegisterFrame(motorOBJ *m, const MotorRegisterFrame *register_frame, uint32_t tick) {
    if (m == NULL || register_frame == NULL || register_frame->motor_id != m->ESC_ID) return false;
    const MotorRegisterDefinition *definition = MOTOR_FindRegisterDefinition(register_frame->rid);
    if (definition == NULL) return false;
    float float_value;
    memcpy(&float_value, &register_frame->raw_value, sizeof(float_value));
    /* 用序列号包围写操作，保证其他任务获取快照时得到同一批数据。 */
    ++m->telemetry_sequence;
    switch (register_frame->rid) {
        case 0x07U: m->MST_ID = register_frame->raw_value; m->registers.MST_ID = register_frame->raw_value; break;
        case 0x08U: m->ESC_ID = register_frame->raw_value; m->registers.ESC_ID = register_frame->raw_value; break;
        case 0x09U: m->TIMEOUT = register_frame->raw_value; m->registers.TIMEOUT = register_frame->raw_value; break;
        case 0x0AU: m->CTRL_MODE = register_frame->raw_value; m->registers.CTRL_MODE = register_frame->raw_value; break;
        case 0x3CU: m->VBus = float_value; m->registers.VBus = float_value; break;
        case 0x51U: m->xout = float_value; m->registers.xout = float_value; break;
        case 0x3EU: m->Xout_raw_d = float_value; m->registers.Xout_raw_d = float_value; break;
        default: --m->telemetry_sequence; return false;
    }
    /* 有效位来自共享定义，避免解析逻辑再次维护一份 RID 到有效位映射。 */
    m->registers.valid_mask |= definition->valid_mask;
    m->registers.update_tick = tick;
    ++m->telemetry_sequence;
    return true;
}

/**
 * @brief 清除本轮寄存器接收状态。
 * @details 只清有效位和时间，不清旧值；页面依据有效位显示 WAIT。
 */
void MOTOR_ClearRegisterData(motorOBJ *m) {
    if (m == NULL) return;
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    m->registers.valid_mask = 0U;
    m->registers.update_tick = 0U;
    if (!primask) __enable_irq();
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
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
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
    memcpy(&snapshot->registers, &m->registers, sizeof(snapshot->registers));
    if (!primask) __enable_irq();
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
