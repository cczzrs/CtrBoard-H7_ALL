#ifndef __REDIS_TASK_H__
#define __REDIS_TASK_H__

#include <stdint.h>
#include <string.h>
/**

    缓存 - 多个任务之间共享的缓存数据

 */
/* ------------------------------ 数据类型 ------------------------------ */
/**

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
*/

typedef struct {
    uint32_t ID;
    uint32_t UID;
    uint32_t LAB;
    uint32_t KEY;
    uint8_t status;
} XINTIAO_;
static XINTIAO_ XINTIAO_Record; // 心跳记录


#endif
