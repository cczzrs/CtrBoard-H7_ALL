#include "xintiao_protocol.h"

#include <string.h>

static void put_u16_le(uint8_t *destination, uint16_t value)
{
    destination[0] = (uint8_t)value;
    destination[1] = (uint8_t)(value >> 8U);
}

static void put_u32_le(uint8_t *destination, uint32_t value)
{
    destination[0] = (uint8_t)value;
    destination[1] = (uint8_t)(value >> 8U);
    destination[2] = (uint8_t)(value >> 16U);
    destination[3] = (uint8_t)(value >> 24U);
}

uint16_t XintiaoProtocol_GetU16Le(const uint8_t *source)
{
    return (uint16_t)source[0] | ((uint16_t)source[1] << 8U);
}

uint32_t XintiaoProtocol_GetU32Le(const uint8_t *source)
{
    return (uint32_t)source[0] |
           ((uint32_t)source[1] << 8U) |
           ((uint32_t)source[2] << 16U) |
           ((uint32_t)source[3] << 24U);
}

uint64_t XintiaoProtocol_GetU64Le(const uint8_t *source)
{
    uint64_t value = 0U;

    for (uint8_t index = 0U; index < 8U; ++index) {
        value |= (uint64_t)source[index] << (index * 8U);
    }
    return value;
}

uint16_t XintiaoProtocol_Crc16(const uint8_t *data, size_t length)
{
    uint16_t crc = 0xffffU;

    if (data == NULL && length != 0U) return 0U;
    for (size_t index = 0U; index < length; ++index) {
        crc ^= (uint16_t)data[index] << 8U;
        for (uint8_t bit = 0U; bit < 8U; ++bit) {
            crc = (crc & 0x8000U) != 0U
                      ? (uint16_t)((crc << 1U) ^ 0x1021U)
                      : (uint16_t)(crc << 1U);
        }
    }
    return crc;
}

void XintiaoProtocol_Init(XintiaoParser *parser)
{
    if (parser == NULL) return;
    memset(parser, 0, sizeof(*parser));
}

static void parser_keep_trailing_sof(XintiaoParser *parser)
{
    uint8_t keep = parser->length != 0U &&
                   parser->buffer[parser->length - 1U] == XINTIAO_PROTOCOL_SOF_0;

    parser->length = keep ? 1U : 0U;
    parser->expected_length = 0U;
    if (keep) parser->buffer[0] = XINTIAO_PROTOCOL_SOF_0;
}

XintiaoParseResult XintiaoProtocol_PushByte(XintiaoParser *parser,
                                             uint8_t byte,
                                             XintiaoFrame *frame)
{
    if (parser == NULL || frame == NULL) return XINTIAO_PARSE_BAD_LENGTH;

    if (parser->length == 0U) {
        if (byte == XINTIAO_PROTOCOL_SOF_0) {
            parser->buffer[0] = byte;
            parser->length = 1U;
        }
        return XINTIAO_PARSE_NONE;
    }

    if (parser->length == 1U) {
        if (byte == XINTIAO_PROTOCOL_SOF_1) {
            parser->buffer[1] = byte;
            parser->length = 2U;
        } else if (byte != XINTIAO_PROTOCOL_SOF_0) {
            parser->length = 0U;
        }
        return XINTIAO_PARSE_NONE;
    }

    if (parser->length >= sizeof(parser->buffer)) {
        parser_keep_trailing_sof(parser);
        return XINTIAO_PARSE_BAD_LENGTH;
    }

    parser->buffer[parser->length++] = byte;
    if (parser->length == XINTIAO_PROTOCOL_HEADER_SIZE) {
        uint16_t payload_length = XintiaoProtocol_GetU16Le(&parser->buffer[8]);
        if (payload_length > XINTIAO_PROTOCOL_MAX_PAYLOAD) {
            parser_keep_trailing_sof(parser);
            return XINTIAO_PARSE_BAD_LENGTH;
        }
        parser->expected_length = XINTIAO_PROTOCOL_HEADER_SIZE +
                                  payload_length + XINTIAO_PROTOCOL_CRC_SIZE;
    }

    if (parser->expected_length == 0U || parser->length < parser->expected_length) {
        return XINTIAO_PARSE_NONE;
    }

    uint16_t payload_length = XintiaoProtocol_GetU16Le(&parser->buffer[8]);
    uint16_t received_crc = XintiaoProtocol_GetU16Le(
        &parser->buffer[XINTIAO_PROTOCOL_HEADER_SIZE + payload_length]);
    uint16_t calculated_crc = XintiaoProtocol_Crc16(
        &parser->buffer[2], 8U + payload_length);

    if (received_crc != calculated_crc) {
        parser_keep_trailing_sof(parser);
        return XINTIAO_PARSE_BAD_CRC;
    }

    frame->version = parser->buffer[2];
    frame->type = parser->buffer[3];
    frame->sequence = XintiaoProtocol_GetU32Le(&parser->buffer[4]);
    frame->payload_length = payload_length;
    if (payload_length != 0U) {
        memcpy(frame->payload, &parser->buffer[10], payload_length);
    }
    parser->length = 0U;
    parser->expected_length = 0U;
    return XINTIAO_PARSE_FRAME;
}

size_t XintiaoProtocol_EncodeAck(uint32_t sequence,
                                 XintiaoAckStatus status,
                                 uint8_t *output,
                                 size_t output_size)
{
    if (output == NULL || output_size < XINTIAO_PROTOCOL_ACK_FRAME_SIZE) return 0U;

    output[0] = XINTIAO_PROTOCOL_SOF_0;
    output[1] = XINTIAO_PROTOCOL_SOF_1;
    output[2] = XINTIAO_PROTOCOL_VERSION;
    output[3] = XINTIAO_FRAME_ACK;
    put_u32_le(&output[4], sequence);
    put_u16_le(&output[8], 1U);
    output[10] = (uint8_t)status;
    put_u16_le(&output[11], XintiaoProtocol_Crc16(&output[2], 9U));
    return XINTIAO_PROTOCOL_ACK_FRAME_SIZE;
}

bool XintiaoProtocol_SequenceIsForward(uint32_t candidate, uint32_t previous)
{
    return candidate != 0U && (int32_t)(candidate - previous) > 0;
}

bool XintiaoProtocol_FrameMatches(const XintiaoFrame *frame,
                                  uint32_t sequence,
                                  uint8_t type,
                                  const uint8_t *payload,
                                  uint16_t payload_length)
{
    if (frame == NULL || frame->sequence != sequence || frame->type != type ||
        frame->payload_length != payload_length) {
        return false;
    }
    if (payload_length == 0U) return true;
    return payload != NULL && memcmp(frame->payload, payload, payload_length) == 0;
}
