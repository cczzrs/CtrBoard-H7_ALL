#include "lcd_action.h"
#include "lcd.h"
#include "motor.h"
#include "can_bsp.h"
#include "fdcan.h"
#include <stdio.h>

extern motorOBJ motorOBJ_1;
extern motorOBJ motorOBJ_2;
extern motorOBJ motorOBJ_3;
extern motorOBJ motorOBJ_4;
extern motorOBJ motorOBJ_5;
extern motorOBJ motorOBJ_6;
extern motorOBJ motorOBJ_7;
extern float vbus;
extern volatile uint16_t adc_val[2];

#define MOTOR_COUNT 7U
#define HEARTBEAT_TIMEOUT_MS 300U
#define UI_REFRESH_MS 150U

typedef enum { PAGE_OVERVIEW, PAGE_DETAIL, PAGE_EDIT, PAGE_DATA, PAGE_SYSTEM, PAGE_CONFIRM } uiPage;
typedef enum { JOY_NONE, JOY_UP, JOY_DOWN, JOY_LEFT, JOY_RIGHT, JOY_PRESS, JOY_BACK } joystickEvent;
typedef enum { ACTION_RESET_ALL, ACTION_ENABLE_ALL, ACTION_DISABLE_ALL } systemAction;

static uiPage current_page;
static uint8_t selected_motor_id;
static uint8_t focus_index;
static uint8_t edit_index;
static uint8_t edit_active;
static uint8_t page_dirty;
static systemAction pending_action;
static uint32_t last_draw_tick;
static char notice[32];

static motorOBJ *get_motor(uint8_t id) {
    switch (id) {
        case 1: return &motorOBJ_1; case 2: return &motorOBJ_2;
        case 3: return &motorOBJ_3; case 4: return &motorOBJ_4;
        case 5: return &motorOBJ_5; case 6: return &motorOBJ_6;
        case 7: return &motorOBJ_7; default: return &motorOBJ_1;
    }
}

static FDCAN_HandleTypeDef *get_can(uint8_t id) { return (id <= 4U) ? &hfdcan1 : &hfdcan2; }
static uint8_t online(const motorSnapshot *s, uint32_t now) {
    return s->last_rx_valid && (uint32_t)(now - s->last_feedback_tick) <= HEARTBEAT_TIMEOUT_MS;
}

/* QT169 ADC resistor ladder defaults.  Tune these five windows after board measurement. */
static joystickEvent joystick_read(void) {
    uint16_t value = adc_val[1];
    if (value < 5000U) return JOY_UP;
    if (value >= 10000U && value < 20000U) return JOY_DOWN;
    if (value >= 24000U && value < 34000U) return JOY_LEFT;
    if (value >= 38000U && value < 48000U) return JOY_RIGHT;
    if (value >= 52000U && value < 60000U) return JOY_PRESS;
    return JOY_NONE;
}

static joystickEvent joystick_event(void) {
    static joystickEvent last = JOY_NONE;
    static uint32_t changed_at;
    static uint32_t repeat_at;
    static uint8_t short_sent;
    static uint8_t long_sent;
    joystickEvent now = joystick_read();
    uint32_t tick = HAL_GetTick();
    if (now != last) {
        last = now;
        changed_at = tick;
        repeat_at = tick + 350U;
        short_sent = 0U;
        long_sent = 0U;
        return JOY_NONE;
    }
    if (now == JOY_NONE || (uint32_t)(tick - changed_at) < 35U) return JOY_NONE;
    if (!short_sent) {
        short_sent = 1U;
        return now;
    }
    if (now == JOY_PRESS && !long_sent && (uint32_t)(tick - changed_at) >= 800U) {
        long_sent = 1U;
        return JOY_BACK;
    }
    if (now != JOY_PRESS && (int32_t)(tick - repeat_at) >= 0) {
        repeat_at = tick + 120U;
        return now;
    }
    return JOY_NONE;
}

static const char *state_text(uint8_t state) {
    if (state == 0U) return "OFF";
    if (state == 1U) return "RUN";
    if (state == 13U) return "LOST";
    return "FAULT";
}

static uint16_t state_color(uint8_t is_online, uint8_t state) {
    if (!is_online) return GRAY;
    if (state == 1U) return GREEN;
    if (state == 0U) return YELLOW;
    return RED;
}

static void show_text(uint16_t x, uint16_t y, const char *text, uint16_t fg, uint16_t bg, uint8_t size) {
    LCD_ShowString(x, y, (const uint8_t *)text, fg, bg, size, 0);
}

static void draw_header(const char *title, uint32_t now) {
    uint8_t count = 0U;
    for (uint8_t i = 1U; i <= MOTOR_COUNT; ++i) {
        motorSnapshot s;
        MOTOR_GetSnapshot(get_motor(i), &s);
        if (online(&s, now)) ++count;
    }
    char right[32];
    snprintf(right, sizeof(right), "%u/7 %4.1fV", count, vbus);
    LCD_Fill(0, 0, LCD_W, 22, DARKBLUE);
    show_text(4, 4, title, WHITE, DARKBLUE, 12);
    show_text(190, 4, right, CYAN, DARKBLUE, 12);
    LCD_DrawLine(0, 23, LCD_W - 1, 23, GRAY);
}

static void draw_footer(const char *text) {
    LCD_Fill(0, 224, LCD_W, LCD_H, BLACK);
    LCD_DrawLine(0, 223, LCD_W - 1, 223, GRAY);
    show_text(4, 227, text, LIGHTBLUE, BLACK, 12);
}

static void draw_overview(uint32_t now) {
    char line[48];
    LCD_Fill(0, 24, LCD_W, 223, BLACK);
    draw_header("MOTOR OVERVIEW", now);
    show_text(8, 29, "ID  LINK  STATE    POS       VEL", LIGHTGREEN, BLACK, 12);
    for (uint8_t i = 1U; i <= MOTOR_COUNT; ++i) {
        motorSnapshot s;
        uint16_t y = 48U + (uint16_t)(i - 1U) * 23U;
        uint8_t is_online;
        MOTOR_GetSnapshot(get_motor(i), &s);
        is_online = online(&s, now);
        uint16_t bg = (focus_index == (uint8_t)(i - 1U)) ? DARKBLUE : BLACK;
        uint16_t fg = (focus_index == (uint8_t)(i - 1U)) ? WHITE : state_color(is_online, s.state);
        LCD_Fill(4, y - 2U, LCD_W - 4U, y + 16U, bg);
        snprintf(line, sizeof(line), "M%u  %s   %-5s %6.2f %7.2f", i, is_online ? "OK " : "---", state_text(s.state), s.pos, s.vel);
        show_text(8, y, line, fg, bg, 12);
    }
    LCD_Fill(4, 211, LCD_W - 4U, 221, (focus_index == 7U) ? DARKBLUE : BLACK);
    show_text(8, 211, "SYSTEM: reset / enable / disable", (focus_index == 7U) ? WHITE : YELLOW, (focus_index == 7U) ? DARKBLUE : BLACK, 12);
    draw_footer("UP/DN select  PRESS open  HOLD back");
}

static void draw_detail(uint32_t now) {
    motorSnapshot s;
    char line[48];
    uint8_t is_online;
    MOTOR_GetSnapshot(get_motor(selected_motor_id), &s);
    is_online = online(&s, now);
    LCD_Fill(0, 24, LCD_W, 223, BLACK);
    draw_header("MOTOR DETAIL", now);
    snprintf(line, sizeof(line), "M%u  %s  %s", selected_motor_id, is_online ? "ONLINE" : "HEARTBEAT LOST", state_text(s.state));
    show_text(10, 32, line, state_color(is_online, s.state), BLACK, 16);
    snprintf(line, sizeof(line), "POS %7.3f rad", s.pos); show_text(18, 65, line, WHITE, BLACK, 16);
    snprintf(line, sizeof(line), "VEL %7.3f rad/s", s.vel); show_text(18, 90, line, WHITE, BLACK, 16);
    snprintf(line, sizeof(line), "TOR %7.3f Nm", s.tor); show_text(18, 115, line, WHITE, BLACK, 16);
    snprintf(line, sizeof(line), "MOS %5.1f C  COIL %5.1f C", s.temp_mos, s.temp_rotor); show_text(18, 143, line, YELLOW, BLACK, 12);
    snprintf(line, sizeof(line), "TGT P %.2f V %.2f", s.target_pos, s.target_sped); show_text(18, 169, line, CYAN, BLACK, 12);
    snprintf(line, sizeof(line), "KP %.1f KD %.2f I %.2f", s.kp, s.kd, s.current); show_text(18, 188, line, CYAN, BLACK, 12);
    draw_footer("LEFT back  RIGHT edit  PRESS CAN data");
}

static void draw_edit(uint32_t now) {
    static const char *labels[] = { "POS rad", "SPED rad/s", "KP", "KD", "TOR Nm" };
    motorSnapshot s;
    char line[40];
    float values[5];
    MOTOR_GetSnapshot(get_motor(selected_motor_id), &s);
    values[0] = s.target_pos; values[1] = s.target_sped; values[2] = s.kp; values[3] = s.kd; values[4] = s.current;
    LCD_Fill(0, 24, LCD_W, 223, BLACK);
    draw_header(edit_active ? "EDIT VALUE" : "MIT PARAMETERS", now);
    for (uint8_t i = 0U; i < 5U; ++i) {
        uint16_t y = 45U + (uint16_t)i * 29U;
        uint16_t bg = (edit_index == i) ? DARKBLUE : BLACK;
        LCD_Fill(8, y - 3U, LCD_W - 8U, y + 19U, bg);
        snprintf(line, sizeof(line), "%c %-10s %8.3f", (edit_index == i) ? '>' : ' ', labels[i], values[i]);
        show_text(14, y, line, (edit_index == i && edit_active) ? YELLOW : WHITE, bg, 16);
    }
    draw_footer(edit_active ? "LEFT/RIGHT change  PRESS save" : "UP/DN select  PRESS edit  LEFT back");
}

static void draw_frame(uint16_t y, const char *label, const uint8_t *frame, uint8_t valid, uint32_t tick) {
    char line[72];
    if (!valid) { snprintf(line, sizeof(line), "%s: no data", label); }
    else { snprintf(line, sizeof(line), "%s %lu: %02X %02X %02X %02X", label, (unsigned long)tick, frame[0], frame[1], frame[2], frame[3]); }
    show_text(8, y, line, valid ? WHITE : GRAY, BLACK, 12);
    if (valid) { snprintf(line, sizeof(line), "            %02X %02X %02X %02X", frame[4], frame[5], frame[6], frame[7]); show_text(8, y + 16U, line, CYAN, BLACK, 12); }
}

static void draw_data(uint32_t now) {
    motorSnapshot s;
    char line[48];
    MOTOR_GetSnapshot(get_motor(selected_motor_id), &s);
    LCD_Fill(0, 24, LCD_W, 223, BLACK);
    draw_header("CAN TX / RX", now);
    snprintf(line, sizeof(line), "M%u CAN%u  RX %s", selected_motor_id, selected_motor_id <= 4U ? 1U : 2U, online(&s, now) ? "ONLINE" : "TIMEOUT");
    show_text(8, 35, line, GREEN, BLACK, 12);
    draw_frame(62, "TX", s.last_tx_frame, s.last_tx_valid, s.last_tx_tick);
    draw_frame(111, "RX", s.last_rx_frame, s.last_rx_valid, s.last_feedback_tick);
    snprintf(line, sizeof(line), "RX state %s  P %.2f V %.2f T %.2f", state_text(s.state), s.pos, s.vel, s.tor);
    show_text(8, 171, line, YELLOW, BLACK, 12);
    draw_footer("LEFT back  RIGHT edit");
}

static const char *action_name(systemAction action) {
    if (action == ACTION_RESET_ALL) return "RESET ALL TARGETS";
    if (action == ACTION_ENABLE_ALL) return "ENABLE ALL MOTORS";
    return "DISABLE ALL MOTORS";
}

static void draw_system(uint32_t now) {
    static const char *items[] = { "Reset all targets", "Enable all motors", "Disable all motors", "Back" };
    LCD_Fill(0, 24, LCD_W, 223, BLACK);
    draw_header("SYSTEM ACTIONS", now);
    for (uint8_t i = 0U; i < 4U; ++i) {
        uint16_t y = 52U + (uint16_t)i * 32U;
        uint16_t bg = (focus_index == i) ? DARKBLUE : BLACK;
        LCD_Fill(8, y - 3U, LCD_W - 8U, y + 20U, bg);
        show_text(18, y, items[i], (focus_index == i) ? WHITE : (i == 2U ? RED : YELLOW), bg, 16);
    }
    show_text(18, 190, notice, LIGHTGREEN, BLACK, 12);
    draw_footer("UP/DN select  PRESS confirm  LEFT back");
}

static void draw_confirm(uint32_t now) {
    LCD_Fill(0, 24, LCD_W, 223, BLACK);
    draw_header("CONFIRM ACTION", now);
    show_text(20, 72, action_name(pending_action), RED, BLACK, 16);
    show_text(20, 108, "Press = execute", YELLOW, BLACK, 16);
    show_text(20, 136, "Left or hold = cancel", WHITE, BLACK, 16);
    draw_footer("PRESS confirm  LEFT/HOLD cancel");
}

static void draw_current(uint32_t now) {
    if (!page_dirty && (uint32_t)(now - last_draw_tick) < UI_REFRESH_MS) return;
    switch (current_page) {
        case PAGE_OVERVIEW: draw_overview(now); break;
        case PAGE_DETAIL: draw_detail(now); break;
        case PAGE_EDIT: draw_edit(now); break;
        case PAGE_DATA: draw_data(now); break;
        case PAGE_SYSTEM: draw_system(now); break;
        case PAGE_CONFIRM: draw_confirm(now); break;
    }
    page_dirty = 0U;
    last_draw_tick = now;
}

static void set_page(uiPage page) { current_page = page; page_dirty = 1U; }

static void adjust_parameter(int8_t sign) {
    motorOBJ *m = get_motor(selected_motor_id);
    if (edit_index == 0U) { m->POS += sign * 0.1f; if (m->POS < -12.5f) m->POS = -12.5f; if (m->POS > 12.5f) m->POS = 12.5f; }
    if (edit_index == 1U) { m->SPED += sign * 0.5f; if (m->SPED < -30.0f) m->SPED = -30.0f; if (m->SPED > 30.0f) m->SPED = 30.0f; }
    if (edit_index == 2U) { m->KP += sign * 5.0f; if (m->KP < 0.0f) m->KP = 0.0f; if (m->KP > 500.0f) m->KP = 500.0f; }
    if (edit_index == 3U) { m->KD += sign * 0.1f; if (m->KD < 0.0f) m->KD = 0.0f; if (m->KD > 5.0f) m->KD = 5.0f; }
    if (edit_index == 4U) { m->I += sign * 0.1f; if (m->I < -28.0f) m->I = -28.0f; if (m->I > 28.0f) m->I = 28.0f; }
    page_dirty = 1U;
}

static void execute_action(systemAction action) {
    uint8_t frame[8];
    for (uint8_t id = 1U; id <= MOTOR_COUNT; ++id) {
        if (action == ACTION_RESET_ALL) MOTOR_ResetTargets(get_motor(id));
        else {
            if (action == ACTION_ENABLE_ALL) MOTOR_GetEnableFrame(frame); else MOTOR_GetDisableFrame(frame);
            (void)fdcanx_send_data(get_can(id), id, frame, 8U);
        }
    }
    snprintf(notice, sizeof(notice), "%s DONE", action == ACTION_RESET_ALL ? "RESET" : (action == ACTION_ENABLE_ALL ? "ENABLE" : "DISABLE"));
}

void LCD_Action_Init(void) {
    current_page = PAGE_OVERVIEW;
    selected_motor_id = 1U;
    focus_index = 0U;
    edit_index = 0U;
    edit_active = 0U;
    pending_action = ACTION_RESET_ALL;
    notice[0] = '\0';
    page_dirty = 1U;
    last_draw_tick = 0U;
    LCD_Fill(0, 0, LCD_W, LCD_H, BLACK);
}

void LCD_Action_Loop(void) {
    joystickEvent event = joystick_event();
    if (current_page == PAGE_OVERVIEW) {
        if (event == JOY_UP) { focus_index = (focus_index == 0U) ? 7U : focus_index - 1U; page_dirty = 1U; }
        else if (event == JOY_DOWN) { focus_index = (focus_index == 7U) ? 0U : focus_index + 1U; page_dirty = 1U; }
        else if (event == JOY_PRESS) { if (focus_index < 7U) { selected_motor_id = focus_index + 1U; set_page(PAGE_DETAIL); } else { focus_index = 0U; set_page(PAGE_SYSTEM); } }
    } else if (current_page == PAGE_DETAIL) {
        if (event == JOY_LEFT || event == JOY_BACK) set_page(PAGE_OVERVIEW);
        else if (event == JOY_RIGHT) { edit_active = 0U; set_page(PAGE_EDIT); }
        else if (event == JOY_PRESS) set_page(PAGE_DATA);
    } else if (current_page == PAGE_EDIT) {
        if (event == JOY_BACK) { edit_active = 0U; set_page(PAGE_DETAIL); }
        else if (!edit_active && event == JOY_LEFT) set_page(PAGE_DETAIL);
        else if (!edit_active && event == JOY_UP) { edit_index = (edit_index == 0U) ? 4U : edit_index - 1U; page_dirty = 1U; }
        else if (!edit_active && event == JOY_DOWN) { edit_index = (edit_index == 4U) ? 0U : edit_index + 1U; page_dirty = 1U; }
        else if (event == JOY_PRESS) { edit_active = !edit_active; page_dirty = 1U; }
        else if (edit_active && event == JOY_LEFT) adjust_parameter(-1);
        else if (edit_active && event == JOY_RIGHT) adjust_parameter(1);
    } else if (current_page == PAGE_DATA) {
        if (event == JOY_LEFT || event == JOY_BACK) set_page(PAGE_DETAIL);
        else if (event == JOY_RIGHT) { edit_active = 0U; set_page(PAGE_EDIT); }
    } else if (current_page == PAGE_SYSTEM) {
        if (event == JOY_LEFT || event == JOY_BACK) { focus_index = 7U; set_page(PAGE_OVERVIEW); }
        else if (event == JOY_UP) { focus_index = (focus_index == 0U) ? 3U : focus_index - 1U; page_dirty = 1U; }
        else if (event == JOY_DOWN) { focus_index = (focus_index == 3U) ? 0U : focus_index + 1U; page_dirty = 1U; }
        else if (event == JOY_PRESS) { if (focus_index == 3U) { focus_index = 7U; set_page(PAGE_OVERVIEW); } else { pending_action = (systemAction)focus_index; set_page(PAGE_CONFIRM); } }
    } else {
        if (event == JOY_LEFT || event == JOY_BACK) set_page(PAGE_SYSTEM);
        else if (event == JOY_PRESS) { execute_action(pending_action); set_page(PAGE_SYSTEM); }
    }
    draw_current(HAL_GetTick());
}
