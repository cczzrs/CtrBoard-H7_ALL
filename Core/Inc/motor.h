/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    motor.h
  * @brief   
  ******************************************************************************
  * @attention 
  * 电机 对象类
  ******************************************************************************
  ****************************** 寄存器列表及范围 ******************************
  地址(HEX) 地址(DEC)      变量         描述           读写     范围类型
  0x00      0   float     UV_Value    低压保护值      RW      (10.0,fmax]    float
  0x01      1   float     KT_Value    扭矩系数        RW      [0.0,fmax]     float
  0x02      2   float     OT_Value    过温保护值      RW      [80.0,200)     float
  0x03      3   float     OC_Value    过流保护值      RW      (0.0,1.0)      float
  0x04      4   float     ACC         加速度         RW      (0.0,fmax)     float [在非 MIT 模式下使用]
  0x05      5   float     DEC         减速度         RW      [-fmax,0.0)    float [在非 MIT 模式下使用]
  0x06      6   float     MAX_SPD     最大速度       RW      (0.0,fmax]     float
  0x07      7   uint32    MST_ID      反馈    ID     RW         [0,0x7FF]   uint32
  0x08      8   uint32    ESC_ID      接收    ID     RW         [0,0x7FF]   uint32
  0x09      9   uint32    TIMEOUT     超时警报时间    RW      [0,2^32-1]     uint32
  0x0A      10  uint32    CTRL_MODE   控制模式       RW      [0,7]  uint32
  0x0B      11  float     Damp        电机粘滞系数    RO      /      float
  0x0C      12  float     Inertia     电机转动惯量    RO      /      float
  0x0D      13  uint32    hw_ver      保留           RO      /      uint32
  0x0E      14  uint32    sw_ver      软件版本号      RO      /      uint32
  0x0F      15  uint32    SN          SN码           RO /   uint32
  0x10      16  uint32    NPP         电机极对数      RO      /      uint32
  0x11      17  float     Rs          电机相电阻      RO      /      float
  0x12      18  float     Ls          电机相电感      RO      /      float
  0x13      19  float     Flux        电机磁链值      RO      /      float
  0x14      20  float     Gr  齿轮减速比      RO      /      float
  0x15      21  float     PMAX        位置映射范围    RW      (0.0,fmax]     float
  0x16      22  float     VMAX        速度映射范围    RW      (0.0,fmax]     float
  0x17      23  float     TMAX        扭矩映射范围    RW      (0.0,fmax]     float
  0x18      24  float     I_BW        电流环控制带宽  RW      [100.0,1.0e4]  float
  0x19      25  float     KP_ASR      速度环  Kp      RW     [0.0,fmax]  float
  0x1A      26  float     KI_ASR      速度环  Ki      RW    [0.0,fmax]  float
  0x1B      27  float     KP_APR      位置环  Kp      RW    [0.0,fmax]  float
  0x1C      28  float     KI_APR      位置环  Ki      RW    [0.0,fmax]  float
  0x1D      29  float     OV_Value    过压保护值      RW      TBD    float
  0x1E      30  float     GREF        齿轮力矩效率    RW      (0.0,1.0]      float
  0x1F      31  float     Deta        速度环阻尼系数  RW      [1.0,30.0]     float
  0x20      32  float     V_BW        速度环滤波带宽     RW  (0.0,500.0) float
  0x21      33  float     IQ_c1       电流环增强系数     RW  [100.0, 1.0e4] float
  0x22      34  float     VL_c1       速度环增强系数     RW  (0.0,1.0e4] float
  0x23      35  uint32    can_br      CAN    波特率代码  RW [0,4] uint32
  0x24      36  uint32    sub_ver     软件子版本号   RO  / uint32
  0x25      37  uint32    Boot_ver    Boot   版本号  RO / uint32
  0x36      54  float     x_off       输出轴角度偏移     RO  / float
  0x37      55  float     dir         方向   RO  / float
  0x38      56  float     m_off       电机侧角度偏移     RO  / float
  0x3B      59  float     IBase       相电流基准峰值     RO  / float
  0x3C      60  float     VBus        电源电压   RO  / float
  0x3D      61  float     TMOS        MOS    温度    RO / float
  0x3E      62  float     T_CEL       电机线圈温度   RO  / float
  0x3F      63  float     I_U_OFF     U  相电流偏置  RO / float
  0x40      64  float     I_V_OFF     V  相电流偏置  RO / float
  0x41      65  float     I_W_OFF     W  相电流偏置  RO / float
  0x46      70  uint32    isen       .app_ver    电机侧  app 版本 RO / uint32
  0x47      71  uint32    isen       .boot_ver   电机侧  boot 版本 RO / uint32
  0x48      72  uint32    osen       .app_ver    输出轴  app 版本 RO / uint32
  0x49      73  uint32    osen       .boot_ver   输出轴  boot 版本 RO / uint32
  0x50      80  float     p_m         电机当前位置   RO  / float
  0x51      81  float     xout        输出轴位置     RO  / float
  0x52      82  uint32    Xin_raw_d   电机侧原始值   RO  / uint32
  0x53      83  uint32    Xout_raw_d  输出轴原始值   RO  / uint32



  */
/* USER CODE END Header */
/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __MOTOR_H__
#define __MOTOR_H__

/* Includes ------------------------------------------------------------------*/
// #include "main.h"

/* USER CODE BEGIN Includes */
#include <stdint.h>
#include <stdbool.h>
typedef uint32_t uint32;
/* USER CODE END Includes */
/* USER CODE BEGIN Private defines */
/* 目前电机协议统一使用经典 CAN 8 字节数据帧。 */
#define MOTOR_CAN_DATA_LENGTH          8U
#define MOTOR_COUNT                    7U
/* 电机寄存器读取命令码，位于数据帧 D2。 */
#define MOTOR_REGISTER_READ_COMMAND    0x33U
/* 寄存器读写协议使用的固定 发送的标准帧 ID； 0x7FFU */
#define MOTOR_REGISTER_SEND_FRAME_ID        0x7FFU
/* 寄存器读写协议使用的固定 接收的标准帧 ID； 0x000U */
#define MOTOR_REGISTER_RECEIVE_FRAME_ID        0x000U

/* 七个详情寄存器对应的有效位，用于区分“值为 0”和“尚未收到”。 */
#define MOTOR_REG_VALID_MST_ID         (0U)
#define MOTOR_REG_VALID_ESC_ID         (0U)
#define MOTOR_REG_VALID_TMOS           (0U)
#define MOTOR_REG_VALID_CTRL_MODE      (1U << 3)
#define MOTOR_REG_VALID_VBUS           (1U << 4)
#define MOTOR_REG_VALID_XOUT           (1U << 5)
#define MOTOR_REG_VALID_XOUT_RAW       (1U << 6)
#define MOTOR_REG_VALID_ALL            0x7FU

/* 寄存器原始 32 位数据对应的实际数据类型。 */
typedef enum {
    MOTOR_REGISTER_VALUE_UINT32 = 0, /* D4~D7 按小端无符号整数解释。 */
    MOTOR_REGISTER_VALUE_FLOAT32     /* D4~D7 按 IEEE-754 单精度浮点数解释。 */
} MotorRegisterValueType;

/*
 * 单个受支持寄存器的统一描述。
 * 新增寄存器时在 motor.c 的 g_motor_register_definitions 中添加一项，
 * 发送列表、RID 合法性验证和页面有效位判断都会共享该定义。
 */
typedef struct {
    uint8_t rid;                         /* 寄存器地址。 */
    const char *label;                   /* LCD 页面显示名称。 */
    MotorRegisterValueType value_type;   /* 原始值的数据解释方式。 */
    uint32_t valid_mask;                 /* 接收成功后设置的有效位。 */
} MotorRegisterDefinition;

/* 全局共享寄存器数据集及其元素数量，具体内容统一定义在 motor.c。 */
extern const MotorRegisterDefinition g_motor_register_definitions[];
extern const uint8_t g_motor_register_definition_count;

typedef struct {
    uint16_t identifier;                 /* 标准 CAN Identifier，范围 0~0x7FF。 */
    uint8_t dlc;                         /* 数据长度，本协议有效值为 8。 */
    uint8_t data[MOTOR_CAN_DATA_LENGTH]; /* 原始 D0~D7 数据。 */
} MotorCanFrame;

/* 接收帧经过协议识别后的类型。 */
typedef enum {
    MOTOR_CAN_MESSAGE_UNKNOWN = 0, /* 长度或内容不符合当前支持的协议。 */
    MOTOR_CAN_MESSAGE_REGISTER,    /* 电机寄存器读取响应。 */
    MOTOR_CAN_MESSAGE_MIT          /* 电机 MIT 状态反馈。 */
} MotorCanMessageType;

/* 寄存器帧解包后的逻辑字段，不依赖编译器结构体对齐方式。 */
typedef struct {
    uint16_t motor_id;  /* D0/D1 小端组合出的目标电机 ID。 */
    uint8_t command;    /* D2 命令码。 */
    uint8_t rid;        /* D3 寄存器地址。 */
    uint32_t raw_value; /* D4~D7 小端组合出的原始 32 位值。 */
} MotorRegisterFrame;

/* MIT 控制命令的五个物理量，打包函数负责转换为定点数据。 */
typedef struct {
    float pos;     /* 目标位置，单位 rad。 */
    float sped;    /* 目标速度，单位 rad/s。 */
    float kp;      /* 位置比例增益。 */
    float kd;      /* 速度阻尼增益。 */
    float current; /* 目标转矩/电流映射值。 */
} MotorMitCommand;

/* MIT 反馈帧解包后的电机实时状态。 */
typedef struct {
    uint8_t state;    /* 电机状态或故障码。 */
    uint8_t id;       /* 反馈帧 D0 低四位携带的电机 ID。 */
    float pos;        /* 实际位置，单位 rad。 */
    float vel;        /* 实际速度，单位 rad/s。 */
    float tor;        /* 实际扭矩，单位 N·m。 */
    float temp_mos;   /* MOS 温度，单位摄氏度。 */
    float temp_rotor; /* 电机线圈温度，单位摄氏度。 */
} MotorMitFeedback;

/* 单台电机在详情页面使用的寄存器缓存。 */
typedef struct {
    uint32_t MST_ID;     /* 0x07：电机反馈 CAN ID。 */
    uint32_t ESC_ID;     /* 0x08：电机接收 CAN ID。 */
    uint32_t TIMEOUT;    /* 0x09：通信超时计数。 */
    uint32_t CTRL_MODE;  /* 0x0A：当前控制模式。 */
    float VBus;          /* 0x3C：母线电压。 */
    float xout;          /* 0x51：输出轴位置。 */
    float Xout_raw_d; /* 0x53：输出轴原始编码值。 */
    volatile uint32_t valid_mask;  /* 已成功返回的寄存器集合。 */
    volatile uint32_t update_tick; /* 最近一次寄存器更新的系统时刻。 */
} MotorRegisterData;

/**
 * @brief 电机对象结构体
 */
typedef struct motorOBJ 
{
    /** *********************** 电机寄存器数据
        CAN_ID：驱动器 ID 号，CAN 命令使用，16 进制，建议设置成小于16，以免与报错类型冲突；
        Master ID：驱动器反馈信息使用的帧 ID 号，16 进制；
        CAN Timeout：CAN 通讯超时时间设置，整数 32 位，表示多少个计数周期后仍未检测到CAN 命令，进行电机保护，一个计数周期为 50us，只在电机使能时生效；
    */
    // 0x07      7   uint32    MST_ID      反馈ID     RW         [0,0x7FF]   uint32
    uint32 MST_ID; // 反馈ID 默认0x00
    // 0x08      8   uint32    ESC_ID      接收ID     RW         [0,0x7FF]   uint32
    uint32 ESC_ID; // 接收ID (电机ID)
    // 0x09      9   uint32    TIMEOUT     超时警报时间    RW      [0,2^32-1]     uint32
    uint32 TIMEOUT; // 超时警报时间 不开启 0x00
    // 0x0A      10  uint32    CTRL_MODE   控制模式       RW      [0,7]  uint32
    uint32 CTRL_MODE; // MIT 控制模式
    // 0x3C      60  float     VBus        电源电压   RO  / float
    float VBus;
    // 0x51      81  float     xout        输出轴位置     RO  / float
    float xout;
    // 0x53      83  uint32    Xout_raw_d  输出轴原始值   RO  / uint32
    float Xout_raw_d;
    MotorRegisterData registers; /* 寄存器回包缓存，与 MIT 实时反馈分开存放。 */
    volatile float count; /* 本电机收到并成功解析的 CAN 帧调试计数。 */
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
    /** 电机状态
        0——失能；1——使能；2——电机侧未识别；
        3——输出轴未识别；5——读取编码器错误；
        7——读取编码器错误；8——超压；9——欠压；
        A——过电流；B——MOS过温；E——过载；
        C——电机线圈过温；D——通讯丢失；
    */
    uint8_t _state; // 电机状态
    uint8_t _id;    // 电机ID 接收ID ESC_ID
    float _pos;  // 电机位置 单位rad
    float _vel;  // 电机速度 单位rad/s
    float _tor;  // 电机扭矩 单位N-m
    float _temp_mos;  // 电机MOS温度 单位℃
    float _temp_rotor;  // 电机线圈温度 单位℃

    /** *********************** 电机运行参数
        MIT 模式 （ 5个参数 ）
          位置： MIN +-12.5  rad
          速度： MIN +-30    rad/s
          KP：  MIN 0-500    N/r
          KD：  MIN 0-5      N*s/r
          转矩： MIN +-28    N*m
        控制报文     ID 
        CAN数据帧 
        FF FF FF FF FF FF FF FC // 使能数据
        FF FF FF FF FF FF FF FD // 失能数据
        7F FF 7F FO 00 00 07 FF // 全0数据
        7F FF 7F FO 00 00 08 24 // 电流0.5数据

        DO          POS[15:8]
        D1          POS[7:0]
        D2          SPED[11:4]
        D3[7:4]     SPED[3:0] 
        D3[3:0]     KP[11:8] 
        D4          KP[7:0] 
        D5          KD[11:4] 
        D6[7:4]     KD[3:0] 
        D6[3:0]     I[11:8] 
        D7          I[7:0]
        
    */
    float POS;  // 位置： MIN +-12.5  rad
    float SPED; // 速度： MIN +-30    rad/s
    float KP;   // KP：  MIN 0-500    N/r
    float KD;   // KD：  MIN 0-5      N*s/r
    float I;    // 转矩： MIN +-28    N*m

    /* UI telemetry.  These fields are written by the CAN path and read by LCD. */
    volatile uint32_t last_feedback_tick;
    volatile uint32_t last_tx_tick;
    uint8_t last_rx_frame[8];
    uint8_t last_tx_frame[8];
    volatile uint8_t last_rx_valid;
    volatile uint8_t last_tx_valid;
    volatile uint32_t telemetry_sequence;
    
    
}motorOBJ;

typedef struct {
    uint8_t state;
    float pos;
    float vel;
    float tor;
    float temp_mos;
    float temp_rotor;
    float target_pos;
    float target_sped;
    float kp;
    float kd;
    float current;
    uint32_t last_feedback_tick;
    uint32_t last_tx_tick;
    uint8_t last_rx_frame[8];
    uint8_t last_tx_frame[8];
    uint8_t last_rx_valid;
    uint8_t last_tx_valid;
    MotorRegisterData registers;
} motorSnapshot;


/**
    电机初始化参数 匹配 电机ID ESC_ID
*/
void MOTOR_Init(motorOBJ *m, uint32 ESC_ID);
/* 初始化全部 1~7 号电机对象。 */
void MOTOR_InitAll(void);
/* 按实际 ESC_ID 查找电机对象；未找到时返回 NULL。 */
motorOBJ *motor_by_id(uint32_t id);
/* 按 0~6 的数组下标访问电机对象；越界时返回 NULL。 */
motorOBJ *motor_by_i(uint8_t i);

/** 
    生成控制报文 CAN数据帧 
    MIT模式 （ 5个参数 ） 
      位置： MIN +-12.5  rad
      速度： MIN +-30    rad/s
      KP：  MIN 0-500    N/r
      KD：  MIN 0-5      N*s/r
      转矩： MIN +-28    N*m
 */
void MOTOR_GetControlFrame(motorOBJ *m, uint8_t *tx_data);
void MOTOR_GenerateControlFrame(float POS, float SPED, float KP, float KD, float I, uint8_t *tx_data);
/* 将 MIT 物理参数打包为可直接发送的 CAN 帧。 */
void MOTOR_BuildMitControlFrame(const MotorMitCommand *command, MotorCanFrame *frame, uint16_t identifier);
/* 按 RID 查找共享寄存器定义；不存在时返回 NULL。 */
const MotorRegisterDefinition *MOTOR_FindRegisterDefinition(uint8_t rid);
/* 验证 RID 是否存在于全局共享寄存器数据集中。 */
bool MOTOR_IsRegisterRidValid(uint8_t rid);
/* 将 MIT 原始反馈帧解析为物理量；格式非法时返回 false。 */
bool MOTOR_ParseMitFeedback(const MotorCanFrame *frame, MotorMitFeedback *feedback);
/* 根据完整 CAN 帧内容判断寄存器响应、MIT 反馈或未知帧。 */
MotorCanMessageType MOTOR_ClassifyCanFrame(const MotorCanFrame *frame);
/* 构造指定电机、指定 RID 的寄存器读取请求。 */
bool MOTOR_BuildRegisterReadFrame(uint32_t motor_id, uint8_t rid, MotorCanFrame *frame);
/* 解析寄存器响应，并保留 D4~D7 的原始 32 位值。 */
bool MOTOR_ParseRegisterFrame(const MotorCanFrame *frame, MotorRegisterFrame *register_frame);
/* 按 RID 将寄存器响应写入对应电机缓存。 */
bool MOTOR_ApplyRegisterFrame(motorOBJ *m, const MotorRegisterFrame *register_frame, uint32_t tick);
/* 开始新一轮读取前清除有效位，使页面重新显示 WAIT。 */
void MOTOR_ClearRegisterData(motorOBJ *m);

/**
    解析反馈报文 CAN数据帧
 */
void MOTOR_FeedbackParse(motorOBJ *m, MotorMitFeedback feedback);
void MOTOR_RecordTx(motorOBJ *m, const uint8_t *tx_data, uint32_t tick);
void MOTOR_RecordRx(motorOBJ *m, const uint8_t *rx_data, uint32_t tick);
void MOTOR_GetSnapshot(const motorOBJ *m, motorSnapshot *snapshot);
void MOTOR_ResetTargets(motorOBJ *m);

/**
    获取使能报文
 */
void MOTOR_GetEnableFrame(uint8_t *tx_data);

/**
    获取失能报文
 */
void MOTOR_GetDisableFrame(uint8_t *tx_data);

/* USER CODE END Private defines */

#endif /* __MOTOR_H__ */

