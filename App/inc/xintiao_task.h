#ifndef __XINTIAO_TASK_H__
#define __XINTIAO_TASK_H__

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    XINTIAO_STATE_EMPTY = 0,
    XINTIAO_STATE_TOKEN_READY,
    XINTIAO_STATE_LEASE_ACTIVE,
    XINTIAO_STATE_STOPPED,
    XINTIAO_STATE_FAULT
} XintiaoState;

typedef struct {
    XintiaoState state;
    uint64_t session_id;
    uint32_t last_sequence;
    uint32_t last_rx_tick;
    uint32_t lease_remaining_ms;
    uint32_t rx_frames;
    uint32_t crc_errors;
    uint32_t protocol_errors;
    uint32_t replay_errors;
    uint32_t uart_errors;
    uint32_t ring_overflows;
    uint32_t safety_stops;
} XintiaoStatus;

void XintiaoTask_Entry(void const *argument);
bool XintiaoTask_IsLeaseActive(void);
bool XintiaoTask_GetStatus(XintiaoStatus *status);

#endif
