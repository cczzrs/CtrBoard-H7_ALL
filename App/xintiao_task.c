#include "xintiao_task.h"

#include "FreeRTOS.h"
#include "cmsis_os.h"
#include "task.h"
#include "fdcan_task.h"
#include "lcd_action.h"
#include "usart.h"
#include "xintiao_protocol.h"

#include <string.h>

#define XINTIAO_DMA_RX_SIZE             512U
#define XINTIAO_RX_RING_SIZE            1024U
#define XINTIAO_TOKEN_SIZE              43U
#define XINTIAO_LEASE_MIN_MS            1000U
#define XINTIAO_LEASE_MAX_MS            5000U
#define XINTIAO_SESSION_MAX_MS          (30U * 60U * 1000U)
#define XINTIAO_TASK_POLL_MS             10U
#define XINTIAO_UART_TX_TIMEOUT_MS       20U
#define XINTIAO_UART_RESTART_DELAY_MS   100U

typedef struct {
    uint8_t token[XINTIAO_TOKEN_SIZE];
    uint8_t last_payload[XINTIAO_PROTOCOL_MAX_PAYLOAD];
    uint64_t session_id;
    uint32_t token_tick;
    uint32_t last_lease_tick;
    uint32_t lease_ms;
    uint32_t last_sequence;
    uint16_t last_payload_length;
    uint8_t last_type;
    XintiaoAckStatus last_ack;
    bool token_valid;
    bool session_bound;
    bool last_frame_valid;
} XintiaoSession;

/* DMA1 cannot access DTCM. This buffer is intentionally placed in SRAM D2. */
static uint8_t s_dma_rx[XINTIAO_DMA_RX_SIZE]
    __attribute__((section(".ram_d2"), aligned(32)));
static uint8_t s_rx_ring[XINTIAO_RX_RING_SIZE];
static volatile uint16_t s_ring_head;
static volatile uint16_t s_ring_tail;
static volatile uint16_t s_dma_position;
static volatile uint8_t s_ring_overflow_pending;
static volatile uint8_t s_uart_error_pending;
static TaskHandle_t s_task_handle;
static volatile uint8_t s_lease_active;
static XintiaoStatus s_status;
static XintiaoSession s_session;
static XintiaoParser s_parser;

static void status_lock(void)
{
    taskENTER_CRITICAL();
}

static void status_unlock(void)
{
    taskEXIT_CRITICAL();
}

static void status_set_state(XintiaoState state)
{
    status_lock();
    s_status.state = state;
    s_status.session_id = s_session.session_bound ? s_session.session_id : 0U;
    s_status.last_sequence = s_session.last_frame_valid ? s_session.last_sequence : 0U;
    status_unlock();
}

static void notify_task_from_isr(void)
{
    BaseType_t higher_priority_task_woken = pdFALSE;

    if (s_task_handle == NULL) return;
    vTaskNotifyGiveFromISR(s_task_handle, &higher_priority_task_woken);
    portYIELD_FROM_ISR(higher_priority_task_woken);
}

static void ring_push_from_isr(uint8_t byte)
{
    uint16_t next = (uint16_t)((s_ring_head + 1U) % XINTIAO_RX_RING_SIZE);

    if (next == s_ring_tail) {
        s_ring_overflow_pending = 1U;
        return;
    }
    s_rx_ring[s_ring_head] = byte;
    __DMB();
    s_ring_head = next;
}

static bool ring_pop(uint8_t *byte)
{
    bool available = false;

    taskENTER_CRITICAL();
    if (s_ring_tail != s_ring_head) {
        *byte = s_rx_ring[s_ring_tail];
        s_ring_tail = (uint16_t)((s_ring_tail + 1U) % XINTIAO_RX_RING_SIZE);
        available = true;
    }
    taskEXIT_CRITICAL();
    return available;
}

static void ring_clear(void)
{
    taskENTER_CRITICAL();
    s_ring_tail = s_ring_head;
    taskEXIT_CRITICAL();
}

static bool token_is_valid(const uint8_t *token, uint16_t length)
{
    if (length != XINTIAO_TOKEN_SIZE) return false;
    for (uint16_t index = 0U; index < length; ++index) {
        uint8_t value = token[index];
        bool valid = (value >= (uint8_t)'A' && value <= (uint8_t)'Z') ||
                     (value >= (uint8_t)'a' && value <= (uint8_t)'z') ||
                     (value >= (uint8_t)'0' && value <= (uint8_t)'9') ||
                     value == (uint8_t)'-' || value == (uint8_t)'_';
        if (!valid) return false;
    }
    return true;
}

static bool frame_matches_last(const XintiaoFrame *frame)
{
    return s_session.last_frame_valid &&
           XintiaoProtocol_FrameMatches(frame,
                                        s_session.last_sequence,
                                        s_session.last_type,
                                        s_session.last_payload,
                                        s_session.last_payload_length);
}

static void remember_frame(const XintiaoFrame *frame, XintiaoAckStatus status)
{
    s_session.last_sequence = frame->sequence;
    s_session.last_type = frame->type;
    s_session.last_payload_length = frame->payload_length;
    s_session.last_ack = status;
    s_session.last_frame_valid = true;
    if (frame->payload_length != 0U) {
        memcpy(s_session.last_payload, frame->payload, frame->payload_length);
    }

    status_lock();
    s_status.last_sequence = frame->sequence;
    status_unlock();
}

static void record_rx_frame(void)
{
    status_lock();
    ++s_status.rx_frames;
    s_status.last_rx_tick = HAL_GetTick();
    status_unlock();
}

static void record_protocol_error(void)
{
    status_lock();
    ++s_status.protocol_errors;
    status_unlock();
}

static void record_replay_error(void)
{
    status_lock();
    ++s_status.replay_errors;
    status_unlock();
}

static void stop_session(XintiaoState state)
{
    bool should_count = s_session.token_valid || s_lease_active != 0U ||
                        s_status.state != state;

    taskENTER_CRITICAL();
    s_lease_active = 0U;
    taskEXIT_CRITICAL();
    memset(s_session.token, 0, sizeof(s_session.token));
    s_session.token_valid = false;
    s_session.session_bound = false;
    s_session.session_id = 0U;
    s_session.lease_ms = 0U;
    s_session.last_lease_tick = 0U;

    status_lock();
    s_status.state = state;
    s_status.session_id = 0U;
    s_status.lease_remaining_ms = 0U;
    if (should_count) ++s_status.safety_stops;
    status_unlock();

    LCD_Action_RecordHeartbeat(0U);
    FdcanTask_RequestSafetyStop();
}

static bool send_ack(uint32_t sequence, XintiaoAckStatus status)
{
    uint8_t frame[XINTIAO_PROTOCOL_ACK_FRAME_SIZE];
    size_t length = XintiaoProtocol_EncodeAck(sequence, status,
                                               frame, sizeof(frame));

    if (length == 0U ||
        HAL_UART_Transmit(&huart7, frame, (uint16_t)length,
                          XINTIAO_UART_TX_TIMEOUT_MS) != HAL_OK) {
        status_lock();
        ++s_status.uart_errors;
        status_unlock();
        stop_session(XINTIAO_STATE_FAULT);
        return false;
    }
    return true;
}

static XintiaoAckStatus validate_layout(const XintiaoFrame *frame)
{
    switch (frame->type) {
        case XINTIAO_FRAME_TOKEN:
            return frame->payload_length == XINTIAO_TOKEN_SIZE
                       ? XINTIAO_ACK_OK : XINTIAO_ACK_UNSUPPORTED;
        case XINTIAO_FRAME_LEASE_RENEW:
            return frame->payload_length == 12U
                       ? XINTIAO_ACK_OK : XINTIAO_ACK_UNSUPPORTED;
        case XINTIAO_FRAME_SESSION_CLOSE:
        case XINTIAO_FRAME_LEASE_EXPIRED:
        case XINTIAO_FRAME_REMOTE_STOP:
            return frame->payload_length == 8U
                       ? XINTIAO_ACK_OK : XINTIAO_ACK_UNSUPPORTED;
        default:
            return XINTIAO_ACK_UNSUPPORTED;
    }
}

static bool bind_or_match_session(uint64_t session_id)
{
    if (!s_session.session_bound) {
        s_session.session_id = session_id;
        s_session.session_bound = true;
        return true;
    }
    return s_session.session_id == session_id;
}

static void accept_token(const XintiaoFrame *frame)
{
    uint32_t now = HAL_GetTick();

    if (!token_is_valid(frame->payload, frame->payload_length)) {
        record_protocol_error();
        (void)send_ack(frame->sequence, XINTIAO_ACK_BAD_TOKEN);
        return;
    }
    if (s_session.token_valid &&
        memcmp(s_session.token, frame->payload, XINTIAO_TOKEN_SIZE) == 0) {
        record_replay_error();
        (void)send_ack(frame->sequence, XINTIAO_ACK_BAD_SEQUENCE);
        return;
    }

    if (s_session.token_valid || s_lease_active != 0U) {
        stop_session(XINTIAO_STATE_STOPPED);
    }

    memset(&s_session, 0, sizeof(s_session));
    memcpy(s_session.token, frame->payload, XINTIAO_TOKEN_SIZE);
    s_session.token_valid = true;
    s_session.token_tick = now;
    remember_frame(frame, XINTIAO_ACK_OK);
    status_set_state(XINTIAO_STATE_TOKEN_READY);
    (void)send_ack(frame->sequence, XINTIAO_ACK_OK);
}

static void accept_lease(const XintiaoFrame *frame)
{
    uint64_t session_id = XintiaoProtocol_GetU64Le(frame->payload);
    uint32_t lease_ms = XintiaoProtocol_GetU32Le(&frame->payload[8]);

    if (!bind_or_match_session(session_id) ||
        lease_ms < XINTIAO_LEASE_MIN_MS || lease_ms > XINTIAO_LEASE_MAX_MS) {
        record_protocol_error();
        (void)send_ack(frame->sequence, XINTIAO_ACK_INVALID_STATE);
        return;
    }

    s_session.lease_ms = lease_ms;
    s_session.last_lease_tick = HAL_GetTick();
    taskENTER_CRITICAL();
    s_lease_active = 1U;
    taskEXIT_CRITICAL();
    remember_frame(frame, XINTIAO_ACK_OK);
    status_set_state(XINTIAO_STATE_LEASE_ACTIVE);
    status_lock();
    s_status.lease_remaining_ms = lease_ms;
    status_unlock();
    LCD_Action_RecordHeartbeat(1U);
    (void)send_ack(frame->sequence, XINTIAO_ACK_OK);
}

static void accept_terminal_event(const XintiaoFrame *frame)
{
    uint64_t session_id = XintiaoProtocol_GetU64Le(frame->payload);

    if (!bind_or_match_session(session_id)) {
        record_protocol_error();
        (void)send_ack(frame->sequence, XINTIAO_ACK_INVALID_STATE);
        return;
    }

    remember_frame(frame, XINTIAO_ACK_OK);
    stop_session(XINTIAO_STATE_STOPPED);
    (void)send_ack(frame->sequence, XINTIAO_ACK_OK);
}

static void handle_frame(const XintiaoFrame *frame)
{
    record_rx_frame();

    if (frame->type == XINTIAO_FRAME_ACK) {
        record_protocol_error();
        return;
    }
    if (frame->version != XINTIAO_PROTOCOL_VERSION || frame->sequence == 0U ||
        validate_layout(frame) != XINTIAO_ACK_OK) {
        record_protocol_error();
        (void)send_ack(frame->sequence, XINTIAO_ACK_UNSUPPORTED);
        return;
    }

    if (frame_matches_last(frame)) {
        (void)send_ack(frame->sequence, s_session.last_ack);
        return;
    }
    if (s_session.last_frame_valid &&
        frame->sequence == s_session.last_sequence) {
        record_replay_error();
        (void)send_ack(frame->sequence, XINTIAO_ACK_BAD_SEQUENCE);
        return;
    }

    if (frame->type == XINTIAO_FRAME_TOKEN) {
        accept_token(frame);
        return;
    }

    if (!s_session.token_valid) {
        record_protocol_error();
        (void)send_ack(frame->sequence, XINTIAO_ACK_INVALID_STATE);
        return;
    }
    if (!XintiaoProtocol_SequenceIsForward(frame->sequence,
                                            s_session.last_sequence)) {
        record_replay_error();
        (void)send_ack(frame->sequence, XINTIAO_ACK_BAD_SEQUENCE);
        return;
    }

    if (frame->type == XINTIAO_FRAME_LEASE_RENEW) {
        accept_lease(frame);
    } else {
        accept_terminal_event(frame);
    }
}

static void check_timeouts(void)
{
    uint32_t now = HAL_GetTick();

    if (!s_session.token_valid) return;
    if ((uint32_t)(now - s_session.token_tick) >= XINTIAO_SESSION_MAX_MS) {
        stop_session(XINTIAO_STATE_STOPPED);
        return;
    }
    if (s_lease_active != 0U &&
        (uint32_t)(now - s_session.last_lease_tick) >= s_session.lease_ms) {
        stop_session(XINTIAO_STATE_STOPPED);
        return;
    }

    if (s_lease_active != 0U) {
        uint32_t elapsed = now - s_session.last_lease_tick;
        uint32_t remaining = elapsed < s_session.lease_ms
                                 ? s_session.lease_ms - elapsed : 0U;
        status_lock();
        s_status.lease_remaining_ms = remaining;
        status_unlock();
    }
}

static HAL_StatusTypeDef start_uart_receive(void)
{
    s_dma_position = 0U;
    HAL_StatusTypeDef result = HAL_UARTEx_ReceiveToIdle_DMA(
        &huart7, s_dma_rx, XINTIAO_DMA_RX_SIZE);
    if (result == HAL_OK) {
        __HAL_DMA_DISABLE_IT(&hdma_uart7_rx, DMA_IT_HT);
    }
    return result;
}

static void recover_uart(void)
{
    (void)HAL_UART_AbortReceive(&huart7);
    ring_clear();
    XintiaoProtocol_Init(&s_parser);
    stop_session(XINTIAO_STATE_FAULT);

    while (start_uart_receive() != HAL_OK) {
        osDelay(XINTIAO_UART_RESTART_DELAY_MS);
    }
}

void XintiaoTask_Entry(void const *argument)
{
    (void)argument;
    memset(&s_status, 0, sizeof(s_status));
    memset(&s_session, 0, sizeof(s_session));
    XintiaoProtocol_Init(&s_parser);
    s_task_handle = xTaskGetCurrentTaskHandle();
    status_set_state(XINTIAO_STATE_EMPTY);

    if (start_uart_receive() != HAL_OK) {
        status_lock();
        ++s_status.uart_errors;
        status_unlock();
        recover_uart();
    }

    for (;;) {
        (void)ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(XINTIAO_TASK_POLL_MS));

        uint8_t uart_error;
        uint8_t ring_overflow;
        taskENTER_CRITICAL();
        uart_error = s_uart_error_pending;
        ring_overflow = s_ring_overflow_pending;
        s_uart_error_pending = 0U;
        s_ring_overflow_pending = 0U;
        taskEXIT_CRITICAL();

        if (uart_error != 0U || ring_overflow != 0U) {
            status_lock();
            if (uart_error != 0U) ++s_status.uart_errors;
            if (ring_overflow != 0U) ++s_status.ring_overflows;
            status_unlock();
            recover_uart();
            continue;
        }

        uint8_t byte;
        XintiaoFrame frame;
        while (ring_pop(&byte)) {
            XintiaoParseResult result =
                XintiaoProtocol_PushByte(&s_parser, byte, &frame);
            if (result == XINTIAO_PARSE_FRAME) {
                handle_frame(&frame);
            } else if (result == XINTIAO_PARSE_BAD_CRC) {
                status_lock();
                ++s_status.crc_errors;
                status_unlock();
            } else if (result == XINTIAO_PARSE_BAD_LENGTH) {
                record_protocol_error();
            }
        }
        check_timeouts();
    }
}

bool XintiaoTask_IsLeaseActive(void)
{
    return s_lease_active != 0U;
}

bool XintiaoTask_GetStatus(XintiaoStatus *status)
{
    if (status == NULL) return false;
    status_lock();
    *status = s_status;
    status_unlock();
    return true;
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t size)
{
    if (huart != &huart7 || size > XINTIAO_DMA_RX_SIZE) return;

    uint16_t position = (uint16_t)(size % XINTIAO_DMA_RX_SIZE);
    uint16_t previous = s_dma_position;
    if (size == XINTIAO_DMA_RX_SIZE) position = 0U;

    if (position != previous || size == XINTIAO_DMA_RX_SIZE) {
        if (size == XINTIAO_DMA_RX_SIZE || position < previous) {
            for (uint16_t index = previous; index < XINTIAO_DMA_RX_SIZE; ++index) {
                ring_push_from_isr(s_dma_rx[index]);
            }
            for (uint16_t index = 0U; index < position; ++index) {
                ring_push_from_isr(s_dma_rx[index]);
            }
        } else {
            for (uint16_t index = previous; index < position; ++index) {
                ring_push_from_isr(s_dma_rx[index]);
            }
        }
        s_dma_position = position;
        notify_task_from_isr();
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart != &huart7) return;
    s_uart_error_pending = 1U;
    notify_task_from_isr();
}
