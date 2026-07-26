#ifndef __REDIS_TASK_H__
#define __REDIS_TASK_H__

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

/* XINTIAO会话状态由xintiao_task唯一持有，此模块不再保存心跳副本。 */
void redisTask_Entry(void const *argument);


#endif
