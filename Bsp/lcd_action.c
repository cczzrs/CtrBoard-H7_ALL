#include "lcd_action.h"
#include "lcd.h"
#include "motor.h"
#include "fdcan_task.h"
#include <stdio.h>
#include <string.h>

/*
 * LCD 操作系统
 *
 * 设计原则：
 * 1. 一级页面只允许左右切换；上下键只负责当前页面的选择或数值编辑。
 * 2. 单击进入、确认或开始编辑；长按退出编辑或返回上一级。
 * 3. 页面状态、输入状态、业务数据和绘制函数分离，避免页面逻辑互相耦合。
 * 4. 字体只使用 16、24、32 三种大小。
 */

extern motorOBJ motorOBJ_1;
extern motorOBJ motorOBJ_2;
extern motorOBJ motorOBJ_3;
extern motorOBJ motorOBJ_4;
extern motorOBJ motorOBJ_5;
extern motorOBJ motorOBJ_6;
extern motorOBJ motorOBJ_7;
extern float vbus;
extern volatile uint16_t adc_val[2];

/* ------------------------------ 界面配置 ------------------------------ */

#define MOTOR_COUNT                 7U
#define PRIMARY_PAGE_COUNT          5U
#define OVERVIEW_ITEM_COUNT         12U
#define DATA_LOG_CAPACITY           8U
#define DATA_CONTENT_SIZE           24U
#define JOYSTICK_DEBOUNCE_MS        12U
#define JOYSTICK_LONG_PRESS_MS      700U
#define JOYSTICK_REPEAT_START_MS    500U
#define JOYSTICK_REPEAT_MS          500U
#define DEFAULT_HEARTBEAT_MS        300U
#define DEFAULT_REFRESH_MS          250U

#define UI_BG                       BLACK
#define UI_TEXT                     WHITE
#define UI_MUTED                    GRAY
#define UI_SELECTED_BG              WHITE
#define UI_SELECTED_TEXT            BLACK

/* ------------------------------ 数据类型 ------------------------------ */

typedef enum {
    MAIN_OVERVIEW = 0,
    MAIN_DATA,
    MAIN_MOTOR_SWITCH,
    MAIN_SETTINGS,
    MAIN_ABOUT
} PrimaryPage;

typedef enum {
    DETAIL_NONE = 0,
    DETAIL_HEARTBEAT,
    DETAIL_TIME,
    DETAIL_MODEL_LIST,
    DETAIL_COMMAND_LIST,
    DETAIL_DATA_CONTENT,
    DETAIL_POWER,
    DETAIL_MOTOR
} DetailPage;

typedef enum {
    INPUT_NONE = 0,
    INPUT_UP,
    INPUT_DOWN,
    INPUT_LEFT,
    INPUT_RIGHT,
    INPUT_CLICK,
    INPUT_LONG_PRESS
} InputEvent;

typedef enum {
    RAW_NONE = 0,
    RAW_UP,
    RAW_DOWN,
    RAW_LEFT,
    RAW_RIGHT,
    RAW_PRESS
} RawInput;

typedef enum {
    DATA_MODEL = 0,
    DATA_COMMAND
} DataKind;

typedef enum {
    CONFIRM_NONE = 0,
    CONFIRM_RESET_ALL,
    CONFIRM_ENABLE_ALL,
    CONFIRM_DISABLE_ALL,
    CONFIRM_RESET_MOTOR
} ConfirmAction;

typedef struct {
    uint32_t tick;
    uint16_t size;
    uint8_t status;
    uint8_t content[DATA_CONTENT_SIZE];
} DataRecord;

typedef struct {
    DataRecord records[DATA_LOG_CAPACITY];
    volatile uint32_t total_count;
    volatile uint32_t total_size;
    volatile uint8_t write_index;
    volatile uint8_t valid_count;
    volatile uint8_t last_status;
} DataLog;

typedef struct {
    PrimaryPage main_page;
    DetailPage detail_page;
    DataKind data_kind;
    uint8_t cursor;
    uint8_t scroll;
    uint8_t parent_cursor;
    uint8_t parent_scroll;
    uint8_t selected_motor;
    uint8_t selected_record;
    uint8_t editing;
    float edit_value;
    ConfirmAction confirm_action;
    uint8_t full_redraw;
    uint8_t redraw_requested;
    uint32_t last_draw_tick;
} UiState;

typedef struct {
    RawInput candidate;
    RawInput stable;
    uint32_t candidate_tick;
    uint32_t press_tick;
    uint32_t repeat_tick;
    uint8_t long_sent;
} InputState;

/* ------------------------------ 运行数据 ------------------------------ */

static UiState ui;
static InputState input_state;
static DataLog model_log;
static DataLog command_log;
static DataRecord detail_record;

static uint32_t boot_tick;
static uint32_t heartbeat_first_tick;
static uint32_t heartbeat_last_tick;
static uint32_t heartbeat_count;
static uint8_t heartbeat_last_status;
static uint32_t heartbeat_timeout_ms = DEFAULT_HEARTBEAT_MS;
static uint32_t refresh_period_ms = DEFAULT_REFRESH_MS;

static uint32_t world_time_base;
static uint32_t world_time_set_tick;
static uint8_t world_time_valid;

static float measured_power[MOTOR_COUNT];
static uint8_t measured_power_valid[MOTOR_COUNT];
static uint8_t motor_safe[MOTOR_COUNT];

/* ------------------------------ 电机辅助 ------------------------------ */

static motorOBJ *motor_by_id(uint8_t id)
{
    switch (id) {
        case 1U: return &motorOBJ_1;
        case 2U: return &motorOBJ_2;
        case 3U: return &motorOBJ_3;
        case 4U: return &motorOBJ_4;
        case 5U: return &motorOBJ_5;
        case 6U: return &motorOBJ_6;
        default: return &motorOBJ_7;
    }
}

static float abs_float(float value)
{
    return value < 0.0f ? -value : value;
}

static uint8_t motor_online(const motorSnapshot *snapshot, uint32_t now)
{
    return snapshot->last_rx_valid &&
           (uint32_t)(now - snapshot->last_feedback_tick) <= heartbeat_timeout_ms;
}

static float motor_power_w(uint8_t id, const motorSnapshot *snapshot, uint32_t now)
{
    if (!motor_online(snapshot, now)) return 0.0f;
    if (measured_power_valid[id - 1U]) {
        return measured_power[id - 1U];
    }
    return abs_float(snapshot->tor * snapshot->vel);
}

static float total_power_w(uint32_t now)
{
    float total = 0.0f;
    for (uint8_t id = 1U; id <= MOTOR_COUNT; ++id) {
        motorSnapshot snapshot;
        MOTOR_GetSnapshot(motor_by_id(id), &snapshot);
        total += motor_power_w(id, &snapshot, now);
    }
    return total;
}

static const char *motor_state_text(const motorSnapshot *snapshot, uint32_t now)
{
    if (!motor_online(snapshot, now)) return "LOST";
    if (snapshot->state == 1U) return "RUN";
    if (snapshot->state == 0U) return "OFF";
    return "FAULT";
}

static const char *motor_card_state_text(const motorSnapshot *snapshot, uint32_t now)
{
    if (!motor_online(snapshot, now)) return "LOS";
    if (snapshot->state == 1U) return "RUN";
    if (snapshot->state == 0U) return "OFF";
    return "ERR";
}

static uint16_t motor_lamp_color(const motorSnapshot *snapshot, uint32_t now)
{
    if (!motor_online(snapshot, now)) return GRAY;
    if (snapshot->state == 1U) return GREEN;
    if (snapshot->state == 0U) return YELLOW;
    return RED;
}

static void send_motor_switch(uint8_t id)
{
    motorSnapshot snapshot;
    MOTOR_GetSnapshot(motor_by_id(id), &snapshot);
    FdcanTask_RequestMotorState(id, snapshot.state == 1U ? 0U : 1U);
}

/* ------------------------------ 摇杆输入 ------------------------------ */

/* ADC 电阻梯默认窗口；目标板实测变化时只修改此函数。 */
static RawInput read_raw_input(void)
{
    uint16_t value = adc_val[LCD_ADC_INDEX_JOYSTICK];
    if (value == 0U || value > 62000U) return RAW_NONE;
    if (value < 2000U) return RAW_PRESS;
    if (value >= 11000U && value < 14000U) return RAW_DOWN;
    if (value >= 24000U && value < 27000U) return RAW_UP;
    if (value >= 37000U && value < 40000U) return RAW_RIGHT;
    if (value >= 50000U && value < 53000U) return RAW_LEFT;
    return RAW_NONE;
}

/*
 * 单击在按键释放时产生，因而长按不会先误触发一次单击。
 * 方向键稳定后立即触发，并支持长按连发。
 */
static InputEvent read_input_event(void)
{
    uint32_t now = HAL_GetTick();
    RawInput raw = read_raw_input();

    if (raw != input_state.candidate) {
        input_state.candidate = raw;
        input_state.candidate_tick = now;
        return INPUT_NONE;
    }

    if (raw != input_state.stable &&
        (uint32_t)(now - input_state.candidate_tick) >= JOYSTICK_DEBOUNCE_MS) {
        RawInput old = input_state.stable;
        input_state.stable = raw;

        if (old == RAW_PRESS && raw == RAW_NONE) {
            if (!input_state.long_sent) return INPUT_CLICK;
            return INPUT_NONE;
        }

        if (raw == RAW_PRESS) {
            input_state.press_tick = now;
            input_state.long_sent = 0U;
            return INPUT_NONE;
        }

        input_state.repeat_tick = now + JOYSTICK_REPEAT_START_MS;
        if (raw == RAW_UP) return INPUT_UP;
        if (raw == RAW_DOWN) return INPUT_DOWN;
        if (raw == RAW_LEFT) return INPUT_LEFT;
        if (raw == RAW_RIGHT) return INPUT_RIGHT;
    }

    if (input_state.stable == RAW_PRESS && !input_state.long_sent &&
        (uint32_t)(now - input_state.press_tick) >= JOYSTICK_LONG_PRESS_MS) {
        input_state.long_sent = 1U;
        return INPUT_LONG_PRESS;
    }

    if (input_state.stable >= RAW_UP && input_state.stable <= RAW_RIGHT &&
        (int32_t)(now - input_state.repeat_tick) >= 0) {
        input_state.repeat_tick = now + JOYSTICK_REPEAT_MS;
        if (input_state.stable == RAW_UP) return INPUT_UP;
        if (input_state.stable == RAW_DOWN) return INPUT_DOWN;
        if (input_state.stable == RAW_LEFT) return INPUT_LEFT;
        return INPUT_RIGHT;
    }

    return INPUT_NONE;
}

/* ------------------------------ 绘制基础 ------------------------------ */

static void draw_text(uint16_t x, uint16_t y, const char *value,
                      uint16_t foreground, uint16_t background, uint8_t size)
{
    LCD_ShowString(x, y, (const uint8_t *)value, foreground, background, size, 0);
}

static void draw_text_center(uint16_t y, const char *value,
                             uint16_t foreground, uint16_t background, uint8_t size)
{
    uint16_t width = (uint16_t)strlen(value) * (size / 2U);
    uint16_t x = width < LCD_W ? (LCD_W - width) / 2U : 0U;
    draw_text(x, y, value, foreground, background, size);
}

static void draw_title(const char *title)
{
    LCD_Fill(0, 0, LCD_W, 29, UI_BG);
    draw_text_center(2, title, UI_TEXT, UI_BG, 24);
    LCD_DrawLine(0, 30, LCD_W - 1U, 30, UI_MUTED);
}

static void draw_status_lamp(uint16_t x, uint16_t y, uint16_t color)
{
    LCD_Fill(x - 2U, y - 3U, x + 2U, y + 3U, color);
    LCD_Fill(x - 3U, y - 2U, x + 3U, y + 2U, color);
}

static void draw_page_dots(void)
{
    uint16_t start_x = (LCD_W - 52U) / 2U;
    for (uint8_t i = 0U; i < PRIMARY_PAGE_COUNT; ++i) {
        uint16_t color = i == (uint8_t)ui.main_page ? WHITE : GRAY;
        uint8_t radius = i == (uint8_t)ui.main_page ? 3U : 2U;
        Draw_Circle(start_x + i * 13U, 207, radius, color);
    }
}

static void draw_footer(const char *hint, uint8_t show_dots)
{
    LCD_Fill(0, 200, LCD_W, LCD_H, UI_BG);
    if (show_dots) draw_page_dots();
    LCD_DrawLine(0, 218, LCD_W - 1U, 218, UI_MUTED);
    draw_text_center(221, hint, UI_MUTED, UI_BG, 16);
}

static void draw_card(uint16_t x1, uint16_t y1, uint16_t x2, uint16_t y2,
                      const char *text_value, uint16_t lamp_color, uint8_t selected)
{
    uint16_t background = selected ? UI_SELECTED_BG : UI_BG;
    uint16_t foreground = selected ? UI_SELECTED_TEXT : UI_TEXT;
    uint16_t text_y = y1 + (y2 - y1 - 16U) / 2U;

    LCD_Fill(x1, y1, x2, y2, background);
    LCD_DrawRectangle(x1, y1, x2, y2, selected ? WHITE : GRAY);
    draw_status_lamp(x1 + 9U, y1 + (y2 - y1) / 2U, lamp_color);
    draw_text(x1 + 17U, text_y, text_value, foreground, background, 16);
}

static void draw_list_row(uint16_t y, const char *value, uint8_t selected)
{
    uint16_t background = selected ? UI_SELECTED_BG : UI_BG;
    uint16_t foreground = selected ? UI_SELECTED_TEXT : UI_TEXT;
    LCD_Fill(5, y - 1U, LCD_W - 5U, y + 18U, background);
    draw_text(9, y, value, foreground, background, 16);
}

static void format_duration(uint32_t milliseconds, char *buffer, uint16_t buffer_size)
{
    uint32_t seconds = milliseconds / 1000U;
    snprintf(buffer, buffer_size, "%02lu:%02lu:%02lu",
             (unsigned long)(seconds / 3600U),
             (unsigned long)((seconds / 60U) % 60U),
             (unsigned long)(seconds % 60U));
}

/* nano.specs 默认未启用 printf 浮点支持，统一在此转成定点字符串。 */
static void format_fixed(float value, uint8_t decimals, char *buffer, uint16_t buffer_size)
{
    uint32_t scale = decimals == 0U ? 1U : (decimals == 1U ? 10U : (decimals == 2U ? 100U : 1000U));
    uint8_t negative = value < 0.0f;
    float absolute = negative ? -value : value;
    uint32_t scaled = (uint32_t)(absolute * (float)scale + 0.5f);
    uint32_t whole = scaled / scale;
    uint32_t fraction = scaled % scale;

    if (decimals == 0U) {
        snprintf(buffer, buffer_size, "%s%lu", negative ? "-" : "", (unsigned long)whole);
    } else {
        snprintf(buffer, buffer_size, "%s%lu.%0*lu", negative ? "-" : "",
                 (unsigned long)whole, decimals, (unsigned long)fraction);
    }
}

static void format_world_time(uint32_t now, char *buffer, uint16_t buffer_size)
{
    if (!world_time_valid) {
        snprintf(buffer, buffer_size, "NOT SET");
        return;
    }

    uint32_t seconds = world_time_base + (now - world_time_set_tick) / 1000U;
    seconds %= 86400U;
    snprintf(buffer, buffer_size, "UTC %02lu:%02lu:%02lu",
             (unsigned long)(seconds / 3600U),
             (unsigned long)((seconds / 60U) % 60U),
             (unsigned long)(seconds % 60U));
}

/* ------------------------------ 一级页面 ------------------------------ */

static uint16_t heartbeat_color(uint32_t now)
{
    if (heartbeat_count == 0U) return GRAY;
    if (!heartbeat_last_status || (uint32_t)(now - heartbeat_last_tick) > heartbeat_timeout_ms) return RED;
    return GREEN;
}

static uint16_t log_color(const DataLog *log)
{
    if (log->total_count == 0U) return GRAY;
    return log->last_status ? GREEN : RED;
}

/* 总览采用固定网格，不参与列表滚动。上下键按视觉顺序轮换选中卡片。 */
static void draw_overview(uint32_t now, uint8_t full)
{
    char line[32];
    char value[16];
    if (full) {
        LCD_Fill(0, 31, LCD_W, 199, UI_BG);
        draw_title("OVERVIEW");
    }

    snprintf(line, sizeof(line), "HB %s", heartbeat_color(now) == GREEN ? "OK" : "LOST");
    draw_card(2, 33, 91, 64, line, heartbeat_color(now), ui.cursor == 0U);

    char time_text[12];
    format_duration(now - boot_tick, time_text, sizeof(time_text));
    snprintf(line, sizeof(line), "%s", time_text);
    draw_card(95, 33, 184, 64, line, GREEN, ui.cursor == 1U);

    float total_power = total_power_w(now);
    format_fixed(total_power, 0U, value, sizeof(value));
    snprintf(line, sizeof(line), "P %sW", value);
    draw_card(188, 33, 277, 64, line, total_power > 0.0f ? GREEN : GRAY, ui.cursor == 2U);

    snprintf(line, sizeof(line), "MODEL %s #%lu",
             model_log.total_count ? (model_log.last_status ? "OK" : "ERR") : "WAIT",
             (unsigned long)model_log.total_count);
    draw_card(2, 68, 277, 94, line, log_color(&model_log), ui.cursor == 3U);

    snprintf(line, sizeof(line), "COMMAND %s #%lu",
             command_log.total_count ? (command_log.last_status ? "OK" : "ERR") : "WAIT",
             (unsigned long)command_log.total_count);
    draw_card(2, 98, 277, 124, line, log_color(&command_log), ui.cursor == 4U);

    for (uint8_t id = 1U; id <= MOTOR_COUNT; ++id) {
        motorSnapshot snapshot;
        uint8_t slot = id - 1U;
        uint16_t x1 = 2U + (slot % 4U) * 69U;
        uint16_t x2 = x1 + 66U;
        uint16_t y1 = slot < 4U ? 128U : 163U;
        uint16_t y2 = y1 + 31U;
        MOTOR_GetSnapshot(motor_by_id(id), &snapshot);
        snprintf(line, sizeof(line), "M%u %s", id, motor_card_state_text(&snapshot, now));
        draw_card(x1, y1, x2, y2, line, motor_lamp_color(&snapshot, now), ui.cursor == id + 4U);
    }
    /* 第五行保留第 4 个空格，使 M5-M7 与上方四列严格对齐。 */
    LCD_Fill(209, 163, 275, 194, UI_BG);
    LCD_DrawRectangle(209, 163, 275, 194, GRAY);

    if (full) draw_footer("UP/DN SELECT  PRESS OPEN", 1U);
}

static void draw_data_page(uint8_t full)
{
    char line[40];
    if (full) {
        LCD_Fill(0, 31, LCD_W, 199, UI_BG);
        draw_title("DATA CENTER");
    }

    snprintf(line, sizeof(line), "MODEL  #%lu  %luB",
             (unsigned long)model_log.total_count,
             (unsigned long)model_log.total_size);
    draw_list_row(55, line, ui.cursor == 0U);

    snprintf(line, sizeof(line), "COMMAND #%lu  %luB",
             (unsigned long)command_log.total_count,
             (unsigned long)command_log.total_size);
    draw_list_row(91, line, ui.cursor == 1U);

    draw_text(10, 132, "STATUS / TIME / SIZE", UI_MUTED, UI_BG, 16);
    draw_text(10, 154, "PRESS TO OPEN RECORDS", UI_MUTED, UI_BG, 16);
    if (full) draw_footer("UP/DN SELECT  PRESS OPEN", 1U);
}

static void draw_motor_switch_page(uint32_t now, uint8_t full)
{
    char line[32];
    if (full) {
        LCD_Fill(0, 31, LCD_W, 199, UI_BG);
        draw_title("MOTOR SWITCH");
    }

    for (uint8_t id = 1U; id <= MOTOR_COUNT; ++id) {
        motorSnapshot snapshot;
        MOTOR_GetSnapshot(motor_by_id(id), &snapshot);
        snprintf(line, sizeof(line), "MOTOR %u   %s", id, motor_state_text(&snapshot, now));
        draw_list_row(37U + (id - 1U) * 23U, line, ui.cursor == id - 1U);
    }
    if (full) draw_footer("PRESS TOGGLE  UP/DN SELECT", 1U);
}

static void draw_settings_page(uint8_t full)
{
    static const char *action_labels[] = { "RESET ALL TARGETS", "ENABLE ALL", "DISABLE ALL" };
    char line[40];
    if (full) {
        LCD_Fill(0, 31, LCD_W, 199, UI_BG);
        draw_title("SETTINGS");
    }

    snprintf(line, sizeof(line), "HEARTBEAT %lums", (unsigned long)heartbeat_timeout_ms);
    draw_list_row(39, line, ui.cursor == 0U);
    snprintf(line, sizeof(line), "REFRESH   %lums", (unsigned long)refresh_period_ms);
    draw_list_row(68, line, ui.cursor == 1U);
    for (uint8_t i = 0U; i < 3U; ++i) {
        draw_list_row(97U + i * 29U, action_labels[i], ui.cursor == i + 2U);
    }

    if (ui.confirm_action != CONFIRM_NONE) {
        LCD_Fill(14, 47, LCD_W - 14U, 181, UI_SELECTED_BG);
        draw_text_center(67, "CONFIRM ACTION", UI_SELECTED_TEXT, UI_SELECTED_BG, 24);
        draw_text_center(110, "PRESS = YES", UI_SELECTED_TEXT, UI_SELECTED_BG, 24);
        draw_text_center(147, "HOLD = CANCEL", UI_SELECTED_TEXT, UI_SELECTED_BG, 16);
    }
    if (full) draw_footer(ui.editing ? "UP/DN EDIT  HOLD EXIT" : "UP/DN SELECT  PRESS", 1U);
}

static void draw_about_page(uint8_t full)
{
    if (full) {
        LCD_Fill(0, 31, LCD_W, 199, UI_BG);
        draw_title("ABOUT");
    }
    draw_text_center(59, "dmBot Controller", UI_TEXT, UI_BG, 24);
    draw_text_center(101, "STM32H723", UI_TEXT, UI_BG, 24);
    draw_text_center(141, "QT169-TSC12PG01", UI_MUTED, UI_BG, 16);
    draw_text_center(169, "LCD Motor Console", UI_MUTED, UI_BG, 16);
    if (full) draw_footer("LEFT/RIGHT SWITCH PAGE", 1U);
}

/* ------------------------------ 二三级页面 ------------------------------ */

static void draw_heartbeat_detail(uint32_t now, uint8_t full)
{
    char line[32];
    if (full) {
        LCD_Fill(0, 31, LCD_W, 217, UI_BG);
        draw_title("HEARTBEAT");
    }
    LCD_Fill(0, 54, LCD_W, 111, UI_BG);
    snprintf(line, sizeof(line), "%lums",
             (unsigned long)(heartbeat_count ? now - heartbeat_last_tick : 0U));
    draw_text_center(58, line, UI_TEXT, UI_BG, 32);
    draw_text_center(93, "LAST DELAY", UI_MUTED, UI_BG, 16);

    LCD_Fill(0, 122, LCD_W, 179, UI_BG);
    format_duration(heartbeat_count ? now - heartbeat_first_tick : 0U, line, sizeof(line));
    draw_text_center(126, line, UI_TEXT, UI_BG, 32);
    draw_text_center(161, "TOTAL HEARTBEAT TIME", UI_MUTED, UI_BG, 16);
    if (full) draw_footer("HOLD TO BACK", 0U);
}

static void draw_time_detail(uint32_t now, uint8_t full)
{
    char line[32];
    if (full) {
        LCD_Fill(0, 31, LCD_W, 217, UI_BG);
        draw_title("TIME");
    }
    LCD_Fill(0, 54, LCD_W, 111, UI_BG);
    format_duration(now - boot_tick, line, sizeof(line));
    draw_text_center(56, line, UI_TEXT, UI_BG, 32);
    draw_text_center(92, "UPTIME", UI_MUTED, UI_BG, 16);

    LCD_Fill(0, 122, LCD_W, 179, UI_BG);
    format_world_time(now, line, sizeof(line));
    draw_text_center(126, line, UI_TEXT, UI_BG, world_time_valid ? 24 : 32);
    draw_text_center(161, "WORLD TIME", UI_MUTED, UI_BG, 16);
    if (full) draw_footer("HOLD TO BACK", 0U);
}

static DataLog *selected_log(void)
{
    return ui.data_kind == DATA_MODEL ? &model_log : &command_log;
}

static const char *selected_log_title(void)
{
    return ui.data_kind == DATA_MODEL ? "MODEL DATA" : "COMMAND DATA";
}

/* 按时间正序将逻辑序号映射到环形缓冲区物理下标。 */
static uint8_t record_physical_index(const DataLog *log, uint8_t logical_index)
{
    return (uint8_t)((log->write_index + DATA_LOG_CAPACITY - log->valid_count + logical_index) % DATA_LOG_CAPACITY);
}

static void copy_log_snapshot(const DataLog *source, DataLog *destination)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    memcpy(destination, source, sizeof(*destination));
    if (!primask) __enable_irq();
}

static void draw_data_list(uint8_t full)
{
    DataLog snapshot;
    DataLog *source = selected_log();
    DataLog *log = &snapshot;
    char line[44];
    const uint8_t visible_rows = 5U;
    copy_log_snapshot(source, &snapshot);
    if (ui.cursor < ui.scroll) ui.scroll = ui.cursor;
    if (ui.cursor >= ui.scroll + visible_rows) ui.scroll = ui.cursor - visible_rows + 1U;

    if (full) {
        LCD_Fill(0, 31, LCD_W, 217, UI_BG);
        draw_title(selected_log_title());
    }

    snprintf(line, sizeof(line), "LAST:%s  COUNT:%lu  %luB",
             log->total_count ? (log->last_status ? "OK" : "ERR") : "WAIT",
             (unsigned long)log->total_count,
             (unsigned long)log->total_size);
    LCD_Fill(0, 33, LCD_W, 52, UI_BG);
    draw_text(5, 34, line, UI_MUTED, UI_BG, 16);

    for (uint8_t row = 0U; row < visible_rows; ++row) {
        uint8_t logical = ui.scroll + row;
        uint16_t y = 58U + row * 27U;
        if (logical < log->valid_count) {
            DataRecord *record = &log->records[record_physical_index(log, logical)];
            snprintf(line, sizeof(line), "%s T%lu %uB",
                     record->status ? "OK " : "ERR",
                     (unsigned long)record->tick,
                     record->size);
            draw_list_row(y, line, ui.cursor == logical);
        } else {
            LCD_Fill(5, y - 1U, LCD_W - 5U, y + 18U, UI_BG);
        }
    }
    if (full) draw_footer(log->valid_count ? "PRESS DETAIL  HOLD BACK" : "NO DATA  HOLD BACK", 0U);
}

static void draw_data_content(uint8_t full)
{
    DataRecord *record = &detail_record;
    char line[48];
    if (full) {
        LCD_Fill(0, 31, LCD_W, 217, UI_BG);
        draw_title(selected_log_title());
    }

    snprintf(line, sizeof(line), "STATUS: %s", record->status ? "OK" : "ERROR");
    draw_text(7, 38, line, UI_TEXT, UI_BG, 16);
    snprintf(line, sizeof(line), "TIME: %lums", (unsigned long)record->tick);
    draw_text(7, 59, line, UI_TEXT, UI_BG, 16);
    snprintf(line, sizeof(line), "SIZE: %uB", record->size);
    draw_text(7, 80, line, UI_TEXT, UI_BG, 16);
    draw_text(7, 106, "CONTENT (FIRST 24 BYTES)", UI_MUTED, UI_BG, 16);

    for (uint8_t row = 0U; row < 3U; ++row) {
        uint8_t offset = row * 8U;
        snprintf(line, sizeof(line), "%02X %02X %02X %02X %02X %02X %02X %02X",
                 record->content[offset], record->content[offset + 1U],
                 record->content[offset + 2U], record->content[offset + 3U],
                 record->content[offset + 4U], record->content[offset + 5U],
                 record->content[offset + 6U], record->content[offset + 7U]);
        draw_text(7, 130U + row * 21U, line, UI_TEXT, UI_BG, 16);
    }
    if (full) draw_footer("HOLD TO BACK", 0U);
}

static void draw_power_detail(uint32_t now, uint8_t full)
{
    char line[32];
    char value[16];
    if (full) {
        LCD_Fill(0, 31, LCD_W, 217, UI_BG);
        draw_title("MOTOR POWER");
    }
    for (uint8_t id = 1U; id <= MOTOR_COUNT; ++id) {
        motorSnapshot snapshot;
        uint16_t y = 38U + (id - 1U) * 23U;
        MOTOR_GetSnapshot(motor_by_id(id), &snapshot);
        format_fixed(motor_power_w(id, &snapshot, now), 2U, value, sizeof(value));
        snprintf(line, sizeof(line), "MOTOR %u     %s W", id, value);
        LCD_Fill(12, y - 1U, LCD_W - 12U, y + 18U, UI_BG);
        draw_text(17, y, line, UI_TEXT, UI_BG, 16);
    }
    if (full) draw_footer("HOLD TO BACK", 0U);
}

static uint8_t motor_item_editable(uint8_t item)
{
    return item >= 4U && item <= 9U;
}

static void format_motor_item(uint8_t item, uint32_t now, char *line, uint16_t line_size)
{
    motorOBJ *motor = motor_by_id(ui.selected_motor);
    motorSnapshot snapshot;
    char value_a[16];
    char value_b[16];
    float edit_value;
    MOTOR_GetSnapshot(motor, &snapshot);
    edit_value = (ui.editing && ui.cursor == item) ? ui.edit_value : 0.0f;
    switch (item) {
        case 0U: snprintf(line, line_size, "STATE      %s", motor_state_text(&snapshot, now)); break;
        case 1U:
            format_fixed(motor_power_w(ui.selected_motor, &snapshot, now), 2U, value_a, sizeof(value_a));
            snprintf(line, line_size, "POWER      %s W", value_a);
            break;
        case 2U:
            format_fixed(snapshot.temp_mos, 1U, value_a, sizeof(value_a));
            format_fixed(snapshot.temp_rotor, 1U, value_b, sizeof(value_b));
            snprintf(line, line_size, "TEMP       %s / %s C", value_a, value_b);
            break;
        case 3U:
            format_fixed(snapshot.pos, 3U, value_a, sizeof(value_a));
            snprintf(line, line_size, "POSITION   %s rad", value_a);
            break;
        case 4U:
            format_fixed(ui.editing ? edit_value : motor->POS, 2U, value_a, sizeof(value_a));
            snprintf(line, line_size, "PRESET POS %s", value_a);
            break;
        case 5U:
            format_fixed(ui.editing ? edit_value : motor->SPED, 2U, value_a, sizeof(value_a));
            snprintf(line, line_size, "PRESET SPD %s", value_a);
            break;
        case 6U:
            format_fixed(ui.editing ? edit_value : motor->KP, 1U, value_a, sizeof(value_a));
            snprintf(line, line_size, "MIT KP     %s", value_a);
            break;
        case 7U:
            format_fixed(ui.editing ? edit_value : motor->KD, 2U, value_a, sizeof(value_a));
            snprintf(line, line_size, "MIT KD     %s", value_a);
            break;
        case 8U:
            format_fixed(ui.editing ? edit_value : motor->I, 2U, value_a, sizeof(value_a));
            snprintf(line, line_size, "MIT TOR    %s", value_a);
            break;
        case 9U: snprintf(line, line_size, "SAFETY BIT %s", (ui.editing ? edit_value > 0.5f : motor_safe[ui.selected_motor - 1U]) ? "SAFE" : "UNSAFE"); break;
        default: snprintf(line, line_size, "RESET MOTOR TARGETS"); break;
    }
}

static void draw_motor_detail(uint32_t now, uint8_t full)
{
    char title[24];
    char line[40];
    const uint8_t item_count = 11U;
    const uint8_t visible_rows = 8U;
    if (ui.cursor < ui.scroll) ui.scroll = ui.cursor;
    if (ui.cursor >= ui.scroll + visible_rows) ui.scroll = ui.cursor - visible_rows + 1U;

    if (full) {
        LCD_Fill(0, 31, LCD_W, 217, UI_BG);
        snprintf(title, sizeof(title), "MOTOR %u", ui.selected_motor);
        draw_title(title);
    }

    for (uint8_t row = 0U; row < visible_rows; ++row) {
        uint8_t item = ui.scroll + row;
        uint16_t y = 34U + row * 21U;
        if (item >= item_count) break;
        format_motor_item(item, now, line, sizeof(line));
        draw_list_row(y, line, ui.cursor == item);
    }
    if (ui.confirm_action == CONFIRM_RESET_MOTOR) {
        LCD_Fill(14, 49, LCD_W - 14U, 181, UI_SELECTED_BG);
        draw_text_center(67, "RESET TARGETS?", UI_SELECTED_TEXT, UI_SELECTED_BG, 24);
        draw_text_center(110, "PRESS = YES", UI_SELECTED_TEXT, UI_SELECTED_BG, 24);
        draw_text_center(147, "HOLD = CANCEL", UI_SELECTED_TEXT, UI_SELECTED_BG, 16);
    }
    if (full) draw_footer(ui.editing ? "UP/DN EDIT  HOLD EXIT" : "UP/DN SELECT  PRESS", 0U);
}

/* ------------------------------ 页面调度 ------------------------------ */

static void request_full_redraw(void)
{
    ui.full_redraw = 1U;
    ui.redraw_requested = 1U;
    ui.last_draw_tick = 0U;
}

static void request_partial_redraw(void)
{
    ui.redraw_requested = 1U;
}

static void enter_detail(DetailPage page)
{
    ui.parent_cursor = ui.cursor;
    ui.parent_scroll = ui.scroll;
    ui.detail_page = page;
    ui.cursor = 0U;
    ui.scroll = 0U;
    ui.editing = 0U;
    ui.confirm_action = CONFIRM_NONE;
    request_full_redraw();
}

static void draw_current_page(uint32_t now)
{
    uint8_t full = ui.full_redraw;

    if (ui.detail_page == DETAIL_NONE) {
        if (ui.main_page == MAIN_OVERVIEW) draw_overview(now, full);
        else if (ui.main_page == MAIN_DATA) draw_data_page(full);
        else if (ui.main_page == MAIN_MOTOR_SWITCH) draw_motor_switch_page(now, full);
        else if (ui.main_page == MAIN_SETTINGS) draw_settings_page(full);
        else draw_about_page(full);
    } else if (ui.detail_page == DETAIL_HEARTBEAT) draw_heartbeat_detail(now, full);
    else if (ui.detail_page == DETAIL_TIME) draw_time_detail(now, full);
    else if (ui.detail_page == DETAIL_MODEL_LIST || ui.detail_page == DETAIL_COMMAND_LIST) draw_data_list(full);
    else if (ui.detail_page == DETAIL_DATA_CONTENT) draw_data_content(full);
    else if (ui.detail_page == DETAIL_POWER) draw_power_detail(now, full);
    else draw_motor_detail(now, full);

    ui.full_redraw = 0U;
    ui.redraw_requested = 0U;
    ui.last_draw_tick = now;
}

/* ------------------------------ 业务操作 ------------------------------ */

static void reset_all_targets(void)
{
    for (uint8_t id = 1U; id <= MOTOR_COUNT; ++id) {
        MOTOR_ResetTargets(motor_by_id(id));
    }
}

static void switch_all_motors(uint8_t enable)
{
    FdcanTask_RequestAllMotorState(enable);
}

static void execute_confirm_action(void)
{
    if (ui.confirm_action == CONFIRM_RESET_ALL) reset_all_targets();
    else if (ui.confirm_action == CONFIRM_ENABLE_ALL) switch_all_motors(1U);
    else if (ui.confirm_action == CONFIRM_DISABLE_ALL) switch_all_motors(0U);
    ui.confirm_action = CONFIRM_NONE;
    request_full_redraw();
}

static void edit_motor_value(int8_t direction)
{
    if (ui.cursor == 4U) {
        ui.edit_value += direction * 0.1f;
        if (ui.edit_value < -12.5f) ui.edit_value = -12.5f;
        if (ui.edit_value > 12.5f) ui.edit_value = 12.5f;
    } else if (ui.cursor == 5U) {
        ui.edit_value += direction * 0.5f;
        if (ui.edit_value < -30.0f) ui.edit_value = -30.0f;
        if (ui.edit_value > 30.0f) ui.edit_value = 30.0f;
    } else if (ui.cursor == 6U) {
        ui.edit_value += direction * 5.0f;
        if (ui.edit_value < 0.0f) ui.edit_value = 0.0f;
        if (ui.edit_value > 500.0f) ui.edit_value = 500.0f;
    } else if (ui.cursor == 7U) {
        ui.edit_value += direction * 0.1f;
        if (ui.edit_value < 0.0f) ui.edit_value = 0.0f;
        if (ui.edit_value > 5.0f) ui.edit_value = 5.0f;
    } else if (ui.cursor == 8U) {
        ui.edit_value += direction * 0.1f;
        if (ui.edit_value < -28.0f) ui.edit_value = -28.0f;
        if (ui.edit_value > 28.0f) ui.edit_value = 28.0f;
    } else if (ui.cursor == 9U) {
        ui.edit_value = direction > 0 ? 1.0f : 0.0f;
    }
}

static void begin_motor_edit(void)
{
    motorOBJ *motor = motor_by_id(ui.selected_motor);
    if (ui.cursor == 4U) ui.edit_value = motor->POS;
    else if (ui.cursor == 5U) ui.edit_value = motor->SPED;
    else if (ui.cursor == 6U) ui.edit_value = motor->KP;
    else if (ui.cursor == 7U) ui.edit_value = motor->KD;
    else if (ui.cursor == 8U) ui.edit_value = motor->I;
    else ui.edit_value = motor_safe[ui.selected_motor - 1U] ? 1.0f : 0.0f;
    ui.editing = 1U;
}

static void commit_motor_edit(void)
{
    motorOBJ *motor = motor_by_id(ui.selected_motor);
    if (ui.cursor == 4U) motor->POS = ui.edit_value;
    else if (ui.cursor == 5U) motor->SPED = ui.edit_value;
    else if (ui.cursor == 6U) motor->KP = ui.edit_value;
    else if (ui.cursor == 7U) motor->KD = ui.edit_value;
    else if (ui.cursor == 8U) motor->I = ui.edit_value;
    else if (ui.cursor == 9U) motor_safe[ui.selected_motor - 1U] = ui.edit_value > 0.5f;
    ui.editing = 0U;
}

/* ------------------------------ 导航状态机 ------------------------------ */

static uint8_t main_item_count(void)
{
    if (ui.main_page == MAIN_OVERVIEW) return OVERVIEW_ITEM_COUNT;
    if (ui.main_page == MAIN_DATA) return 2U;
    if (ui.main_page == MAIN_MOTOR_SWITCH) return MOTOR_COUNT;
    if (ui.main_page == MAIN_SETTINGS) return 5U;
    return 0U;
}

static void handle_main_page(InputEvent event)
{
    uint8_t count = main_item_count();

    /* 左右键唯一用途：切换一级页面。 */
    if (event == INPUT_LEFT || event == INPUT_RIGHT) {
        int8_t direction = event == INPUT_RIGHT ? -1 : 1;
        ui.main_page = (PrimaryPage)(((int8_t)ui.main_page + direction + PRIMARY_PAGE_COUNT) % PRIMARY_PAGE_COUNT);
        ui.cursor = 0U;
        ui.scroll = 0U;
        ui.editing = 0U;
        ui.confirm_action = CONFIRM_NONE;
        request_full_redraw();
        return;
    }

    if (ui.confirm_action != CONFIRM_NONE) {
        if (event == INPUT_CLICK) execute_confirm_action();
        else if (event == INPUT_LONG_PRESS) {
            ui.confirm_action = CONFIRM_NONE;
            request_full_redraw();
        }
        return;
    }

    if (ui.editing) {
        if (event == INPUT_UP || event == INPUT_DOWN) {
            int32_t direction = event == INPUT_UP ? 1 : -1;
            if (ui.cursor == 0U) {
                int32_t value = (int32_t)heartbeat_timeout_ms + direction * 50;
                if (value < 100) value = 100;
                if (value > 2000) value = 2000;
                heartbeat_timeout_ms = (uint32_t)value;
            } else {
                int32_t value = (int32_t)refresh_period_ms + direction * 50;
                if (value < 100) value = 100;
                if (value > 1000) value = 1000;
                refresh_period_ms = (uint32_t)value;
            }
            request_partial_redraw();
        } else if (event == INPUT_CLICK || event == INPUT_LONG_PRESS) {
            ui.editing = 0U;
            request_full_redraw();
        }
        return;
    }

    if (event == INPUT_UP && count) {
        ui.cursor = ui.cursor == 0U ? count - 1U : ui.cursor - 1U;
        request_partial_redraw();
    } else if (event == INPUT_DOWN && count) {
        ui.cursor = ui.cursor + 1U >= count ? 0U : ui.cursor + 1U;
        request_partial_redraw();
    } else if (event == INPUT_CLICK) {
        if (ui.main_page == MAIN_OVERVIEW) {
            if (ui.cursor == 0U) enter_detail(DETAIL_HEARTBEAT);
            else if (ui.cursor == 1U) enter_detail(DETAIL_TIME);
            else if (ui.cursor == 2U) enter_detail(DETAIL_POWER);
            else if (ui.cursor == 3U) { ui.data_kind = DATA_MODEL; enter_detail(DETAIL_MODEL_LIST); }
            else if (ui.cursor == 4U) { ui.data_kind = DATA_COMMAND; enter_detail(DETAIL_COMMAND_LIST); }
            else {
                ui.selected_motor = ui.cursor - 4U;
                enter_detail(DETAIL_MOTOR);
            }
        } else if (ui.main_page == MAIN_DATA) {
            ui.data_kind = ui.cursor == 0U ? DATA_MODEL : DATA_COMMAND;
            enter_detail(ui.data_kind == DATA_MODEL ? DETAIL_MODEL_LIST : DETAIL_COMMAND_LIST);
        } else if (ui.main_page == MAIN_MOTOR_SWITCH) {
            send_motor_switch(ui.cursor + 1U);
            request_partial_redraw();
        } else if (ui.main_page == MAIN_SETTINGS) {
            if (ui.cursor <= 1U) {
                ui.editing = 1U;
            } else {
                ui.confirm_action = (ConfirmAction)(ui.cursor - 1U);
            }
            request_full_redraw();
        }
    }
}

static void handle_detail_page(InputEvent event)
{
    if (ui.confirm_action == CONFIRM_RESET_MOTOR) {
        if (event == INPUT_CLICK) {
            MOTOR_ResetTargets(motor_by_id(ui.selected_motor));
            ui.confirm_action = CONFIRM_NONE;
            request_full_redraw();
        } else if (event == INPUT_LONG_PRESS) {
            ui.confirm_action = CONFIRM_NONE;
            request_full_redraw();
        }
        return;
    }

    if (ui.editing) {
        if (event == INPUT_UP) {
            edit_motor_value(1);
            request_partial_redraw();
        } else if (event == INPUT_DOWN) {
            edit_motor_value(-1);
            request_partial_redraw();
        } else if (event == INPUT_CLICK) {
            commit_motor_edit();
            request_full_redraw();
        } else if (event == INPUT_LONG_PRESS) {
            ui.editing = 0U;
            request_full_redraw();
        }
        return;
    }

    if (event == INPUT_LONG_PRESS) {
        if (ui.detail_page == DETAIL_DATA_CONTENT) {
            ui.detail_page = ui.data_kind == DATA_MODEL ? DETAIL_MODEL_LIST : DETAIL_COMMAND_LIST;
        } else {
            ui.detail_page = DETAIL_NONE;
            ui.cursor = ui.parent_cursor;
            ui.scroll = ui.parent_scroll;
        }
        request_full_redraw();
        return;
    }

    if (ui.detail_page == DETAIL_MODEL_LIST || ui.detail_page == DETAIL_COMMAND_LIST) {
        DataLog *log = selected_log();
        if (event == INPUT_UP && log->valid_count) {
            ui.cursor = ui.cursor == 0U ? log->valid_count - 1U : ui.cursor - 1U;
            request_partial_redraw();
        } else if (event == INPUT_DOWN && log->valid_count) {
            ui.cursor = ui.cursor + 1U >= log->valid_count ? 0U : ui.cursor + 1U;
            request_partial_redraw();
        } else if (event == INPUT_CLICK && log->valid_count) {
            ui.selected_record = record_physical_index(log, ui.cursor);
            uint32_t primask = __get_PRIMASK();
            __disable_irq();
            memcpy(&detail_record, &log->records[ui.selected_record], sizeof(detail_record));
            if (!primask) __enable_irq();
            ui.detail_page = DETAIL_DATA_CONTENT;
            request_full_redraw();
        }
    } else if (ui.detail_page == DETAIL_MOTOR) {
        const uint8_t item_count = 11U;
        if (event == INPUT_UP) {
            ui.cursor = ui.cursor == 0U ? item_count - 1U : ui.cursor - 1U;
            request_partial_redraw();
        } else if (event == INPUT_DOWN) {
            ui.cursor = ui.cursor + 1U >= item_count ? 0U : ui.cursor + 1U;
            request_partial_redraw();
        } else if (event == INPUT_CLICK) {
            if (motor_item_editable(ui.cursor)) {
                begin_motor_edit();
            } else if (ui.cursor == 10U) {
                ui.confirm_action = CONFIRM_RESET_MOTOR;
            }
            request_full_redraw();
        }
    }
}

/* ------------------------------ 外部数据接口 ------------------------------ */

static void record_data(DataLog *log, const uint8_t *data, uint16_t size, uint8_t status)
{
    DataRecord *record = &log->records[log->write_index];
    uint16_t copy_size = size > DATA_CONTENT_SIZE ? DATA_CONTENT_SIZE : size;

    record->tick = HAL_GetTick() - boot_tick;
    record->size = size;
    record->status = status ? 1U : 0U;
    memset(record->content, 0, sizeof(record->content));
    if (data != NULL && copy_size) memcpy(record->content, data, copy_size);

    log->write_index = (log->write_index + 1U) % DATA_LOG_CAPACITY;
    if (log->valid_count < DATA_LOG_CAPACITY) ++log->valid_count;
    ++log->total_count;
    log->total_size += size;
    log->last_status = status ? 1U : 0U;
    ui.redraw_requested = 1U;
}

void LCD_Action_RecordHeartbeat(uint8_t status)
{
    uint32_t now = HAL_GetTick();
    if (heartbeat_count == 0U) heartbeat_first_tick = now;
    heartbeat_last_tick = now;
    heartbeat_last_status = status ? 1U : 0U;
    ++heartbeat_count;
    ui.redraw_requested = 1U;
}

void LCD_Action_RecordModelData(const uint8_t *data, uint16_t size, uint8_t status)
{
    record_data(&model_log, data, size, status);
}

void LCD_Action_RecordCommandData(const uint8_t *data, uint16_t size, uint8_t status)
{
    record_data(&command_log, data, size, status);
}

void LCD_Action_SetWorldTime(uint32_t unix_seconds)
{
    world_time_base = unix_seconds;
    world_time_set_tick = HAL_GetTick();
    world_time_valid = 1U;
    ui.redraw_requested = 1U;
}

void LCD_Action_SetMotorPower(uint8_t motor_id, float power_w)
{
    if (motor_id < 1U || motor_id > MOTOR_COUNT) return;
    measured_power[motor_id - 1U] = power_w < 0.0f ? 0.0f : power_w;
    measured_power_valid[motor_id - 1U] = 1U;
    ui.redraw_requested = 1U;
}

void LCD_Action_SetMotorSafety(uint8_t motor_id, uint8_t safe)
{
    if (motor_id < 1U || motor_id > MOTOR_COUNT) return;
    motor_safe[motor_id - 1U] = safe ? 1U : 0U;
    ui.redraw_requested = 1U;
}

/* ------------------------------ 公共入口 ------------------------------ */

void LCD_Action_Init(void)
{
    memset(&ui, 0, sizeof(ui));
    memset(&input_state, 0, sizeof(input_state));
    memset(&model_log, 0, sizeof(model_log));
    memset(&command_log, 0, sizeof(command_log));
    memset(measured_power, 0, sizeof(measured_power));
    memset(measured_power_valid, 0, sizeof(measured_power_valid));
    memset(motor_safe, 0, sizeof(motor_safe));

    boot_tick = HAL_GetTick();
    heartbeat_first_tick = 0U;
    heartbeat_last_tick = 0U;
    heartbeat_count = 0U;
    heartbeat_last_status = 0U;
    world_time_valid = 0U;
    heartbeat_timeout_ms = DEFAULT_HEARTBEAT_MS;
    refresh_period_ms = DEFAULT_REFRESH_MS;

    ui.main_page = MAIN_OVERVIEW;
    ui.detail_page = DETAIL_NONE;
    ui.data_kind = DATA_MODEL;
    ui.selected_motor = 1U;
    ui.full_redraw = 1U;
    ui.redraw_requested = 1U;

    LCD_Fill(0, 0, LCD_W, LCD_H, UI_BG);
}

void LCD_Action_Loop(void)
{
    uint32_t now = HAL_GetTick();
    InputEvent event = read_input_event();
    uint8_t periodic;

    if (ui.detail_page == DETAIL_NONE) handle_main_page(event);
    else handle_detail_page(event);

    periodic = (ui.detail_page == DETAIL_NONE &&
                (ui.main_page == MAIN_OVERVIEW || ui.main_page == MAIN_MOTOR_SWITCH)) ||
               ui.detail_page == DETAIL_HEARTBEAT ||
               ui.detail_page == DETAIL_TIME ||
               ui.detail_page == DETAIL_POWER ||
               ui.detail_page == DETAIL_MOTOR;
    periodic = 1U;
    if (ui.redraw_requested || ui.full_redraw ||
        (periodic && (uint32_t)(now - ui.last_draw_tick) >= refresh_period_ms)) {
        draw_current_page(now);
    }
}
