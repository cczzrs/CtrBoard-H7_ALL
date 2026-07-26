#ifndef __XINTIAO_PROTOCOL_H__
#define __XINTIAO_PROTOCOL_H__

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define XINTIAO_PROTOCOL_SOF_0              0x58U
#define XINTIAO_PROTOCOL_SOF_1              0x54U
#define XINTIAO_PROTOCOL_VERSION            0x01U
#define XINTIAO_PROTOCOL_HEADER_SIZE        10U
#define XINTIAO_PROTOCOL_CRC_SIZE           2U
#define XINTIAO_PROTOCOL_MAX_PAYLOAD        256U
#define XINTIAO_PROTOCOL_MAX_FRAME_SIZE     (XINTIAO_PROTOCOL_HEADER_SIZE + \
                                              XINTIAO_PROTOCOL_MAX_PAYLOAD + \
                                              XINTIAO_PROTOCOL_CRC_SIZE)
#define XINTIAO_PROTOCOL_ACK_FRAME_SIZE     13U

typedef enum {
    XINTIAO_FRAME_TOKEN = 0x01,
    XINTIAO_FRAME_LEASE_RENEW = 0x02,
    XINTIAO_FRAME_SESSION_CLOSE = 0x03,
    XINTIAO_FRAME_LEASE_EXPIRED = 0x04,
    XINTIAO_FRAME_REMOTE_STOP = 0x05,
    XINTIAO_FRAME_ACK = 0x81
} XintiaoFrameType;

typedef enum {
    XINTIAO_ACK_OK = 0x00,
    XINTIAO_ACK_UNSUPPORTED = 0x01,
    XINTIAO_ACK_BAD_SEQUENCE = 0x02,
    XINTIAO_ACK_BAD_TOKEN = 0x03,
    XINTIAO_ACK_INVALID_STATE = 0x04
} XintiaoAckStatus;

typedef struct {
    uint8_t version;
    uint8_t type;
    uint32_t sequence;
    uint16_t payload_length;
    uint8_t payload[XINTIAO_PROTOCOL_MAX_PAYLOAD];
} XintiaoFrame;

typedef struct {
    uint8_t buffer[XINTIAO_PROTOCOL_MAX_FRAME_SIZE];
    size_t length;
    size_t expected_length;
} XintiaoParser;

typedef enum {
    XINTIAO_PARSE_NONE = 0,
    XINTIAO_PARSE_FRAME,
    XINTIAO_PARSE_BAD_LENGTH,
    XINTIAO_PARSE_BAD_CRC
} XintiaoParseResult;

void XintiaoProtocol_Init(XintiaoParser *parser);
XintiaoParseResult XintiaoProtocol_PushByte(XintiaoParser *parser,
                                             uint8_t byte,
                                             XintiaoFrame *frame);
uint16_t XintiaoProtocol_Crc16(const uint8_t *data, size_t length);
size_t XintiaoProtocol_EncodeAck(uint32_t sequence,
                                 XintiaoAckStatus status,
                                 uint8_t *output,
                                 size_t output_size);
bool XintiaoProtocol_SequenceIsForward(uint32_t candidate, uint32_t previous);
bool XintiaoProtocol_FrameMatches(const XintiaoFrame *frame,
                                  uint32_t sequence,
                                  uint8_t type,
                                  const uint8_t *payload,
                                  uint16_t payload_length);
uint16_t XintiaoProtocol_GetU16Le(const uint8_t *source);
uint32_t XintiaoProtocol_GetU32Le(const uint8_t *source);
uint64_t XintiaoProtocol_GetU64Le(const uint8_t *source);

#endif
