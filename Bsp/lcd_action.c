#include "lcd_action.h"
#include "cmsis_os.h"
#include "lcd.h"
#include "motor.h"
#include "can_bsp.h"
#include "fdcan.h"
#include "ws2812.h"
#include <stdio.h>

/* 外部变量声明 */
extern motorOBJ motorOBJ_1;
extern motorOBJ motorOBJ_2;
extern motorOBJ motorOBJ_3;
extern motorOBJ motorOBJ_4;
extern motorOBJ motorOBJ_5;
extern motorOBJ motorOBJ_6;
extern motorOBJ motorOBJ_7;

extern float vbus;
extern volatile uint16_t adc_val[2]; // 来自 key_task.c 的 ADC 共享缓存

/* UI 界面定义 */
typedef enum {
    PAGE_MONITOR = 0,
    PAGE_CONTROL,
    PAGE_SYSTEM
} UI_Page;

typedef enum {
    JOY_NONE = 0,
    JOY_UP,
    JOY_DOWN,
    JOY_LEFT,
    JOY_RIGHT,
    JOY_PRESS
} Joystick_Dir;

static UI_Page current_page = PAGE_MONITOR;
static int8_t menu_index = 0;
static motorOBJ *selected_motor = NULL;
static uint8_t selected_motor_id = 1;

static uint8_t page_changed = 1; // 页面切换标志（用于全屏重绘，避免闪烁）
static Joystick_Dir last_joy = JOY_NONE;
static uint32_t last_press_tick = 0;

/* 内部辅助函数 */
static motorOBJ* get_motor_by_id(uint8_t id) {
    switch (id) {
        case 1: return &motorOBJ_1;
        case 2: return &motorOBJ_2;
        case 3: return &motorOBJ_3;
        case 4: return &motorOBJ_4;
        case 5: return &motorOBJ_5;
        case 6: return &motorOBJ_6;
        case 7: return &motorOBJ_7;
        default: return &motorOBJ_1;
    }
}

static FDCAN_HandleTypeDef* get_fdcan_by_motor_id(uint8_t id) {
    if (id >= 1 && id <= 4) {
        return &hfdcan1;
    } else {
        return &hfdcan2;
    }
}

/* 读取摇杆方向及按键 TODO */
static Joystick_Dir Joystick_Read(void)
{
    // PA5 为遥感中心按压键（Low Active）
    // if (HAL_GPIO_ReadPin(GPIOA, ADC1) == GPIO_PIN_RESET) {
    //     return JOY_PRESS;
    // }
    
    // adc_val[1] 是摇杆的模拟电阻梯网络 (16位ADC, 0~65535) TODO
    uint16_t val = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_5); //adc_val[1];
    if (!val) {
        return JOY_NONE;
    }
    // 如果没有按下任何摇杆方向，电压一般接近 VCC (分压后多在 55000~65535)
    if (val < 5000) {
        return JOY_UP;
    } else if (val >= 10000 && val < 20000) {
        return JOY_DOWN;
    } else if (val >= 24000 && val < 34000) {
        return JOY_LEFT;
    } else if (val >= 38000 && val < 48000) {
        return JOY_RIGHT;
    }
    
    return JOY_NONE;
}

/* 摇杆去抖与连按触发 */
static Joystick_Dir GetJoystick_Event(void)
{
    Joystick_Dir current = Joystick_Read();
    uint32_t now = HAL_GetTick();
    
    if (current != last_joy) {
        last_joy = current;
        if (current != JOY_NONE) {
            last_press_tick = now;
            return current; // 触发单击边缘
        }
    } else if (current != JOY_NONE && (now - last_press_tick > 350)) {
        // 长按连发支持 (调参更快速)
        last_press_tick = now - 150; 
        return current;
    }
    return JOY_NONE;
}

/* 初始化 UI 系统 */
void LCD_Action_Init(void)
{
    LCD_Init();
    LCD_Fill(0, 0, LCD_W, LCD_H, BLACK);
    current_page = PAGE_MONITOR;
    menu_index = 0;
    selected_motor = NULL;
    selected_motor_id = 1;
    page_changed = 1;
    last_joy = JOY_NONE;
    last_press_tick = 0;
}

/* 绘制顶部公共状态栏 */
static void Draw_Header(const char *title)
{
    // 绘制深蓝色背景标题栏
    LCD_Fill(0, 0, LCD_W, 25, DARKBLUE);
    LCD_ShowString(5, 5, (uint8_t *)title, WHITE, DARKBLUE, 16, 0);
    
    // 显示电压 VBus
    char v_str[12];
    sprintf(v_str, "%5.2fV", vbus);
    LCD_ShowString(LCD_W - 65, 5, (uint8_t *)v_str, YELLOW, DARKBLUE, 16, 0);
    
    // 分割线
    LCD_DrawLine(0, 25, LCD_W, 25, WHITE);
}

/* 页面0：电机监视器列表 */
static void Page_Monitor_Draw(void)
{
    static int8_t last_menu_index = -1;
    static uint32_t last_refresh_time = 0;
    uint32_t now = HAL_GetTick();
    uint8_t force_redraw = 0;
    if (page_changed) {
        LCD_Fill(0, 26, LCD_W, LCD_H, BLACK);
        Draw_Header("  dmBot Motor Monitor");
        
        // 绘制列表表头
        char header[32];
        snprintf(header, sizeof(header), "ID  STA   POS     VEL  X");
        LCD_ShowString(10, 30, (uint8_t *)header, GREEN, BLACK, 16, 0);
        LCD_DrawLine(5, 48, LCD_W - 5, 48, GRAY);
        page_changed = 0;
        force_redraw = 1;
        last_menu_index = menu_index;
    }

    // 仅在菜单焦点变化、或定时到（200ms）或强制重绘时，刷新局部内容
    if (menu_index != last_menu_index || (now - last_refresh_time >= 200) || force_redraw) {
        char str_buf[64];
        
        // 遍历绘制 8 行
        for (uint8_t i = 1; i <= 8; i++) {
            uint16_t y = 52 + (i - 1) * 20;
            uint16_t text_color = WHITE;
            uint16_t bg_color = BLACK;
            
            // 增量式绘制：只重绘受选区变化影响的行，或全屏定时重刷
            if (force_redraw || (now - last_refresh_time >= 200) || (i - 1) == menu_index || (i - 1) == last_menu_index) {
            // if (force_redraw) {
                // 焦点高亮选中行
                if (menu_index == (i - 1)) {
                    text_color = BLACK;
                    bg_color = CYAN;
                    LCD_Fill(5, y - 2, LCD_W - 5, y + 16, CYAN);
                } else {
                    LCD_Fill(5, y - 2, LCD_W - 5, y + 16, BLACK);
                }
                
                if (i <= 7) {
                    motorOBJ *m = get_motor_by_id(i);
                    // 状态字符串
                    const char *sta_str = (m->_state == 1) ? "EN " : "DIS";
                    if (m->_state > 1) sta_str = "ERR";
                    
                    // 拼装每行内容
                    sprintf(str_buf, "#%d  %s   %6.2f  %6.1f  %6.2f", 
                            i, sta_str, m->_pos, m->_vel, m->_tor);
                    
                    LCD_ShowString(10, y, (uint8_t *)str_buf, text_color, bg_color, 16, 0);
                } else {
                    // 第8行为系统通用设置页面入口
                    LCD_ShowString(10, y, (uint8_t *)" >>  [ SYSTEM MENU ]", 
                                   (menu_index == 7) ? BLACK : YELLOW, bg_color, 16, 0);
                }
            }
        }
        
        // 刷新电压和状态栏
        Draw_Header(" dmBot Motor Monitor");
        
        // 底部帮助栏
        LCD_DrawLine(0, 215, LCD_W, 215, WHITE);
        sprintf(str_buf, "U/D:Sel P:Cfg ADC1:%d", HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_5));
        LCD_ShowString(5, 220, (uint8_t *)str_buf, LIGHTBLUE, BLACK, 16, 0);

        last_menu_index = menu_index;
        if (now - last_refresh_time >= 200) {
            last_refresh_time = now;
        }
    }
}

/* 页面1：单个电机参数细调 */
static void Page_Control_Draw(void)
{
    motorOBJ *m = selected_motor;
    if (m == NULL) return;

    static int8_t last_menu_index = -1;
    static uint32_t last_refresh_time = 0;
    uint32_t now = HAL_GetTick();
    uint8_t force_redraw = 0;

    if (page_changed) {
        LCD_Fill(0, 26, LCD_W, LCD_H, BLACK);
        char title[32];
        sprintf(title, "Motor #%d Param Config", selected_motor_id);
        Draw_Header(title);
        page_changed = 0;
        force_redraw = 1;
        last_menu_index = menu_index;
    }

    if (menu_index != last_menu_index || (now - last_refresh_time >= 200) || force_redraw) {
        char str_buf[64];
        
        // 细调菜单项定义
        const char *item_labels[] = {
            "Motor Status:",
            "Target POS:",
            "Target VEL:",
            "KP Gain:",
            "KD Gain:",
            "Target TOR(I):",
            " <<  [ SAVE & BACK ]"
        };

        for (int i = 0; i < 7; i++) {
            uint16_t y = 40 + i * 24;
            uint16_t text_color = WHITE;
            uint16_t val_color = YELLOW;
            uint16_t bg_color = BLACK;
            
            if (force_redraw || (now - last_refresh_time >= 200) || i == menu_index || i == last_menu_index) {
                if (menu_index == i) {
                    text_color = BLACK;
                    val_color = DARKBLUE;
                    bg_color = CYAN;
                    LCD_Fill(5, y - 2, LCD_W - 5, y + 18, CYAN);
                } else {
                    LCD_Fill(5, y - 2, LCD_W - 5, y + 18, BLACK);
                }

                LCD_ShowString(10, y, (uint8_t *)item_labels[i], text_color, bg_color, 16, 0);

                // 绘制右侧数值
                if (i == 0) {
                    const char *sta_txt = (m->_state == 1) ? "ENABLED " : "DISABLED";
                    LCD_ShowString(140, y, (uint8_t *)sta_txt, val_color, bg_color, 16, 0);
                } else if (i == 1) {
                    sprintf(str_buf, "%6.2f rad", m->POS);
                    LCD_ShowString(140, y, (uint8_t *)str_buf, val_color, bg_color, 16, 0);
                } else if (i == 2) {
                    sprintf(str_buf, "%6.1f r/s", m->SPED);
                    LCD_ShowString(140, y, (uint8_t *)str_buf, val_color, bg_color, 16, 0);
                } else if (i == 3) {
                    sprintf(str_buf, "%6.1f", m->KP);
                    LCD_ShowString(140, y, (uint8_t *)str_buf, val_color, bg_color, 16, 0);
                } else if (i == 4) {
                    sprintf(str_buf, "%6.2f", m->KD);
                    LCD_ShowString(140, y, (uint8_t *)str_buf, val_color, bg_color, 16, 0);
                } else if (i == 5) {
                    sprintf(str_buf, "%6.2f N-m", m->I);
                    LCD_ShowString(140, y, (uint8_t *)str_buf, val_color, bg_color, 16, 0);
                }
            }
        }

        // 刷新电压和状态栏
        char title[32];
        sprintf(title, "Motor #%d Param Config", selected_motor_id);
        Draw_Header(title);

        // 显示电机的实时物理反馈
        LCD_DrawLine(5, 205, LCD_W - 5, 205, GRAY);
        sprintf(str_buf, "Real: P:%5.2f V:%5.1f T:%5.2f", m->_pos, m->_vel, m->_tor);
        LCD_ShowString(10, 210, (uint8_t *)str_buf, GREEN, BLACK, 16, 0);

        // 底部帮助
        LCD_DrawLine(0, 226, LCD_W, 226, WHITE);
        LCD_ShowString(5, 228, (uint8_t *)"L/R:Adjust Val  Press:Act/Back", LIGHTBLUE, BLACK, 12, 0);

        last_menu_index = menu_index;
        if (now - last_refresh_time >= 200) {
            last_refresh_time = now;
        }
    }
}

/* 页面2：系统批量操作菜单 */
static void Page_System_Draw(void)
{
    static int8_t last_menu_index = -1;
    uint8_t force_redraw = 0;

    if (page_changed) {
        LCD_Fill(0, 26, LCD_W, LCD_H, BLACK);
        Draw_Header("System Mass Control");
        page_changed = 0;
        force_redraw = 1;
        last_menu_index = menu_index;
    }

    if (menu_index != last_menu_index || force_redraw) {
        const char *sys_items[] = {
            "1. ENABLE ALL MOTORS",
            "2. DISABLE ALL MOTORS",
            "3. SET SAFE DRAG MODE",
            "4. ZERO ALL TARGETS",
            "5. <<  [ BACK TO MONITOR ]"
        };

        for (int i = 0; i < 5; i++) {
            uint16_t y = 50 + i * 30;
            uint16_t text_color = WHITE;
            uint16_t bg_color = BLACK;
            
            if (force_redraw || i == menu_index || i == last_menu_index) {
                if (menu_index == i) {
                    text_color = BLACK;
                    bg_color = CYAN;
                    LCD_Fill(10, y - 4, LCD_W - 10, y + 20, CYAN);
                } else {
                    LCD_Fill(10, y - 4, LCD_W - 10, y + 20, BLACK);
                }

                if (i == 4) text_color = (menu_index == i) ? BLACK : YELLOW;
                LCD_ShowString(20, y, (uint8_t *)sys_items[i], text_color, bg_color, 16, 0);
            }
        }

        Draw_Header("System Mass Control");

        // 底部提示
        LCD_DrawLine(0, 220, LCD_W, 220, WHITE);
        LCD_ShowString(10, 224, (uint8_t *)"Press joystick to execute action", LIGHTBLUE, BLACK, 12, 0);

        last_menu_index = menu_index;
    }
}

/* 执行系统批量命令 */
static void Execute_System_Action(int8_t action_idx)
{
    uint8_t cmd[8];
    FDCAN_HandleTypeDef *hfdcan;

    // 清空屏幕局部，显示正在执行的动画或文字
    LCD_Fill(20, 202, LCD_W - 20, 218, BLACK);
    LCD_ShowString(20, 202, (uint8_t *)"Executing... Please wait", RED, BLACK, 16, 0);

    switch (action_idx) {
        case 0: // 启用所有电机
            MOTOR_GetEnableFrame(cmd);
            for (uint8_t i = 1; i <= 7; i++) {
                hfdcan = get_fdcan_by_motor_id(i);
                fdcanx_send_data(hfdcan, i, cmd, 8);
                osDelay(10);
            }
            LCD_Fill(20, 202, LCD_W - 20, 218, BLACK);
            LCD_ShowString(20, 202, (uint8_t *)"All Motors Enabled!", GREEN, BLACK, 16, 0);
            break;

        case 1: // 禁用所有电机
            MOTOR_GetDisableFrame(cmd);
            for (uint8_t i = 1; i <= 7; i++) {
                hfdcan = get_fdcan_by_motor_id(i);
                fdcanx_send_data(hfdcan, i, cmd, 8);
                osDelay(10);
            }
            LCD_Fill(20, 202, LCD_W - 20, 218, BLACK);
            LCD_ShowString(20, 202, (uint8_t *)"All Motors Disabled!", YELLOW, BLACK, 16, 0);
            break;

        case 2: // 设置安全拖动模式（零刚度加1.0阻尼）
            for (uint8_t i = 1; i <= 7; i++) {
                motorOBJ *m = get_motor_by_id(i);
                m->POS = 0.0f;
                m->SPED = 0.0f;
                m->KP = 0.0f;
                m->KD = 1.0f;
                m->I = 0.0f;
            }
            LCD_Fill(20, 202, LCD_W - 20, 218, BLACK);
            LCD_ShowString(20, 202, (uint8_t *)"Safe Drag Mode Configured", GREEN, BLACK, 16, 0);
            break;

        case 3: // 所有控制参数归零
            for (uint8_t i = 1; i <= 7; i++) {
                motorOBJ *m = get_motor_by_id(i);
                m->POS = 0.0f;
                m->SPED = 0.0f;
                m->KP = 0.0f;
                m->KD = 0.0f;
                m->I = 0.0f;
            }
            LCD_Fill(20, 202, LCD_W - 20, 218, BLACK);
            LCD_ShowString(20, 202, (uint8_t *)"All Targets Zeroed", GREEN, BLACK, 16, 0);
            break;
    }
    osDelay(600); // 停留一下看清结果
    page_changed = 1; // 刷新页面
}

/* 主控制循环 */
void LCD_Action_Loop(void)
{
    Joystick_Dir joy = GetJoystick_Event();

    switch (current_page) {
        
        case PAGE_MONITOR:
            // 监视器页交互
            if (joy == JOY_UP) {
                menu_index--;
                if (menu_index < 0) menu_index = 7; // 回绕到 [SYS MENU]
            } else if (joy == JOY_DOWN) {
                menu_index++;
                if (menu_index > 7) menu_index = 0;
            } else if (joy == JOY_PRESS) {
                if (menu_index < 7) {
                    // 选中了第 1~7 号电机，进入该电机的参数细调界面
                    selected_motor_id = menu_index + 1;
                    selected_motor = get_motor_by_id(selected_motor_id);
                    current_page = PAGE_CONTROL;
                    menu_index = 0; // 调参页从第0项开始
                    page_changed = 1;
                } else {
                    // 进入系统操作界面
                    current_page = PAGE_SYSTEM;
                    menu_index = 0;
                    page_changed = 1;
                }
            }
            Page_Monitor_Draw();
            break;

        case PAGE_CONTROL:
            // 参数配置页交互
            if (joy == JOY_UP) {
                menu_index--;
                if (menu_index < 0) menu_index = 6;
            } else if (joy == JOY_DOWN) {
                menu_index++;
                if (menu_index > 6) menu_index = 0;
            } else if (joy == JOY_LEFT || joy == JOY_RIGHT) {
                motorOBJ *m = selected_motor;
                float step = (joy == JOY_RIGHT) ? 1.0f : -1.0f;

                switch (menu_index) {
                    case 0: // 切换电机使能状态
                        if (joy == JOY_RIGHT && m->_state != 1) {
                            uint8_t cmd[8];
                            MOTOR_GetEnableFrame(cmd);
                            fdcanx_send_data(get_fdcan_by_motor_id(selected_motor_id), selected_motor_id, cmd, 8);
                        } else if (joy == JOY_LEFT && m->_state == 1) {
                            uint8_t cmd[8];
                            MOTOR_GetDisableFrame(cmd);
                            fdcanx_send_data(get_fdcan_by_motor_id(selected_motor_id), selected_motor_id, cmd, 8);
                        }
                        break;
                    case 1: // POS (单次加减0.1rad)
                        m->POS += step * 0.1f;
                        if (m->POS < -12.5f) m->POS = -12.5f;
                        if (m->POS > 12.5f) m->POS = 12.5f;
                        break;
                    case 2: // SPED (单次加减0.5 r/s)
                        m->SPED += step * 0.5f;
                        if (m->SPED < -30.0f) m->SPED = -30.0f;
                        if (m->SPED > 30.0f) m->SPED = 30.0f;
                        break;
                    case 3: // KP (单次加减5.0)
                        m->KP += step * 5.0f;
                        if (m->KP < 0.0f) m->KP = 0.0f;
                        if (m->KP > 500.0f) m->KP = 500.0f;
                        break;
                    case 4: // KD (单次加减0.1)
                        m->KD += step * 0.1f;
                        if (m->KD < 0.0f) m->KD = 0.0f;
                        if (m->KD > 5.0f) m->KD = 5.0f;
                        break;
                    case 5: // I/TOR (单次加减0.1N-m)
                        m->I += step * 0.1f;
                        if (m->I < -28.0f) m->I = -28.0f;
                        if (m->I > 28.0f) m->I = 28.0f;
                        break;
                }
            } else if (joy == JOY_PRESS) {
                if (menu_index == 0) {
                    // 按钮按下同样可以一键切换使能
                    uint8_t cmd[8];
                    if (selected_motor->_state == 1) {
                        MOTOR_GetDisableFrame(cmd);
                    } else {
                        MOTOR_GetEnableFrame(cmd);
                    }
                    fdcanx_send_data(get_fdcan_by_motor_id(selected_motor_id), selected_motor_id, cmd, 8);
                } else if (menu_index == 6) {
                    // 返回监视器页面
                    current_page = PAGE_MONITOR;
                    menu_index = selected_motor_id - 1; // 焦点退回对应行
                    page_changed = 1;
                }
            }
            Page_Control_Draw();
            break;

        case PAGE_SYSTEM:
            // 系统操作页交互
            if (joy == JOY_UP) {
                menu_index--;
                if (menu_index < 0) menu_index = 4;
            } else if (joy == JOY_DOWN) {
                menu_index++;
                if (menu_index > 4) menu_index = 0;
            } else if (joy == JOY_PRESS) {
                if (menu_index < 4) {
                    Execute_System_Action(menu_index);
                } else {
                    // 返回主监视页
                    current_page = PAGE_MONITOR;
                    menu_index = 7; // 退回 [SYS MENU] 行
                    page_changed = 1;
                }
            }
            Page_System_Draw();
            break;
    }
}
