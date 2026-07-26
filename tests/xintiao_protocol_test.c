#include "xintiao_protocol.h"

#include <assert.h>
#include <stdio.h>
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

static size_t make_frame(uint8_t type,
                         uint32_t sequence,
                         const uint8_t *payload,
                         uint16_t payload_length,
                         uint8_t *output)
{
    output[0] = XINTIAO_PROTOCOL_SOF_0;
    output[1] = XINTIAO_PROTOCOL_SOF_1;
    output[2] = XINTIAO_PROTOCOL_VERSION;
    output[3] = type;
    put_u32_le(&output[4], sequence);
    put_u16_le(&output[8], payload_length);
    if (payload_length != 0U) memcpy(&output[10], payload, payload_length);
    put_u16_le(&output[10 + payload_length],
               XintiaoProtocol_Crc16(&output[2], 8U + payload_length));
    return 12U + payload_length;
}

static XintiaoParseResult feed(XintiaoParser *parser,
                                XintiaoFrame *frame,
                                const uint8_t *data,
                                size_t length)
{
    XintiaoParseResult result = XINTIAO_PARSE_NONE;
    for (size_t index = 0U; index < length; ++index) {
        result = XintiaoProtocol_PushByte(parser, data[index], frame);
    }
    return result;
}

int main(void)
{
    static const uint8_t token[] =
        "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopq";
    uint8_t raw[XINTIAO_PROTOCOL_MAX_FRAME_SIZE];
    XintiaoParser parser;
    XintiaoFrame frame;

    assert(sizeof(token) - 1U == 43U);
    assert(XintiaoProtocol_Crc16((const uint8_t *)"123456789", 9U) == 0x29b1U);

    size_t length = make_frame(XINTIAO_FRAME_TOKEN, 0xfffffff0U,
                               token, (uint16_t)(sizeof(token) - 1U), raw);
    XintiaoProtocol_Init(&parser);
    const uint8_t noise[] = {0x00U, 0x58U, 0x00U, 0x58U};
    assert(feed(&parser, &frame, noise, sizeof(noise)) == XINTIAO_PARSE_NONE);
    assert(feed(&parser, &frame, &raw[1], 8U) == XINTIAO_PARSE_NONE);
    assert(feed(&parser, &frame, &raw[9], length - 9U) == XINTIAO_PARSE_FRAME);
    assert(frame.type == XINTIAO_FRAME_TOKEN);
    assert(frame.sequence == 0xfffffff0U);
    assert(frame.payload_length == 43U);
    assert(memcmp(frame.payload, token, 43U) == 0);
    assert(XintiaoProtocol_FrameMatches(&frame, 0xfffffff0U,
                                        XINTIAO_FRAME_TOKEN, token, 43U));
    uint8_t changed_token[43];
    memcpy(changed_token, token, sizeof(changed_token));
    changed_token[42] ^= 0x01U;
    assert(!XintiaoProtocol_FrameMatches(&frame, 0xfffffff0U,
                                         XINTIAO_FRAME_TOKEN,
                                         changed_token, 43U));
    assert(!XintiaoProtocol_FrameMatches(&frame, 0xfffffff1U,
                                         XINTIAO_FRAME_TOKEN, token, 43U));

    uint8_t lease_payload[12] = {0};
    size_t lease_length = make_frame(XINTIAO_FRAME_LEASE_RENEW, 2U,
                                     lease_payload, sizeof(lease_payload), raw);
    assert(feed(&parser, &frame, raw, lease_length) == XINTIAO_PARSE_FRAME);
    assert(frame.type == XINTIAO_FRAME_LEASE_RENEW);

    uint8_t maximum_payload[XINTIAO_PROTOCOL_MAX_PAYLOAD];
    for (size_t index = 0U; index < sizeof(maximum_payload); ++index) {
        maximum_payload[index] = (uint8_t)index;
    }
    size_t maximum_length = make_frame(0x7fU, 3U, maximum_payload,
                                       sizeof(maximum_payload), raw);
    assert(maximum_length == XINTIAO_PROTOCOL_MAX_FRAME_SIZE);
    assert(feed(&parser, &frame, raw, maximum_length) == XINTIAO_PARSE_FRAME);
    assert(frame.payload_length == XINTIAO_PROTOCOL_MAX_PAYLOAD);
    assert(memcmp(frame.payload, maximum_payload, sizeof(maximum_payload)) == 0);

    lease_length = make_frame(XINTIAO_FRAME_LEASE_RENEW, 4U,
                              lease_payload, sizeof(lease_payload), raw);
    raw[lease_length - 1U] ^= 0x01U;
    assert(feed(&parser, &frame, raw, lease_length) == XINTIAO_PARSE_BAD_CRC);

    XintiaoProtocol_Init(&parser);
    const uint8_t bad_length[] = {
        0x58U, 0x54U, 0x01U, 0x01U, 1U, 0U, 0U, 0U, 0x01U, 0x01U
    };
    assert(feed(&parser, &frame, bad_length, sizeof(bad_length)) ==
           XINTIAO_PARSE_BAD_LENGTH);

    uint8_t ack[XINTIAO_PROTOCOL_ACK_FRAME_SIZE];
    assert(XintiaoProtocol_EncodeAck(25U, XINTIAO_ACK_OK, ack, sizeof(ack)) ==
           sizeof(ack));
    XintiaoProtocol_Init(&parser);
    assert(feed(&parser, &frame, ack, sizeof(ack)) == XINTIAO_PARSE_FRAME);
    assert(frame.type == XINTIAO_FRAME_ACK && frame.sequence == 25U);
    assert(frame.payload_length == 1U && frame.payload[0] == XINTIAO_ACK_OK);

    assert(XintiaoProtocol_SequenceIsForward(11U, 10U));
    assert(!XintiaoProtocol_SequenceIsForward(10U, 10U));
    assert(!XintiaoProtocol_SequenceIsForward(9U, 10U));
    assert(XintiaoProtocol_SequenceIsForward(1U, 0xfffffff0U));
    assert(!XintiaoProtocol_SequenceIsForward(0U, 0xffffffffU));

    puts("xintiao_protocol_test: PASS");
    return 0;
}
