#include "redis_task.h"


/**

    缓存 - 多个任务之间共享的缓存数据

 */

static XINTIAO_ XINTIAO_Record = {status: 0}; // 心跳记录


void redisTask_Entry(void const * argument) {
    
}