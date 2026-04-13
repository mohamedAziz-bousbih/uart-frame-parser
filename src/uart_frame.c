/**
 * @file uart_frame.c
 * @brief UART frame encoder and parser implementation.
 */

#include "uart_frame.h"

/* -------------------------------------------------------------------------
 * CRC-8/MAXIM  (polynomial 0x31, init 0x00, reflect in/out, XOR out 0x00)
 * Pre-computed lookup table for speed on small MCUs.
 * ---------------------------------------------------------------------- */

static const uint8_t CRC8_TABLE[256] = {
    0x00, 0x5e, 0xbc, 0xe2, 0x61, 0x3f, 0xdd, 0x83,
    0xc2, 0x9c, 0x7e, 0x20, 0xa3, 0xfd, 0x1f, 0x41,
    0x9d, 0xc3, 0x21, 0x7f, 0xfc, 0xa2, 0x40, 0x1e,
    0x5f, 0x01, 0xe3, 0xbd, 0x3e, 0x60, 0x82, 0xdc,
    0x23, 0x7d, 0x9f, 0xc1, 0x42, 0x1c, 0xfe, 0xa0,
    0xe1, 0xbf, 0x5d, 0x03, 0x80, 0xde, 0x3c, 0x62,
    0xbe, 0xe0, 0x02, 0x5c, 0xdf, 0x81, 0x63, 0x3d,
    0x7c, 0x22, 0xc0, 0x9e, 0x1d, 0x43, 0xa1, 0xff,
    0x46, 0x18, 0xfa, 0xa4, 0x27, 0x79, 0x9b, 0xc5,
    0x84, 0xda, 0x38, 0x66, 0xe5, 0xbb, 0x59, 0x07,
    0xdb, 0x85, 0x67, 0x39, 0xba, 0xe4, 0x06, 0x58,
    0x19, 0x47, 0xa5, 0xfb, 0x78, 0x26, 0xc4, 0x9a,
    0x65, 0x3b, 0xd9, 0x87, 0x04, 0x5a, 0xb8, 0xe6,
    0xa7, 0xf9, 0x1b, 0x45, 0xc6, 0x98, 0x7a, 0x24,
    0xf8, 0xa6, 0x44, 0x1a, 0x99, 0xc7, 0x25, 0x7b,
    0x3a, 0x64, 0x86, 0xd8, 0x5b, 0x05, 0xe7, 0xb9,
    0x8c, 0xd2, 0x30, 0x6e, 0xed, 0xb3, 0x51, 0x0f,
    0x4e, 0x10, 0xf2, 0xac, 0x2f, 0x71, 0x93, 0xcd,
    0x11, 0x4f, 0xad, 0xf3, 0x70, 0x2e, 0xcc, 0x92,
    0xd3, 0x8d, 0x6f, 0x31, 0xb2, 0xec, 0x0e, 0x50,
    0xaf, 0xf1, 0x13, 0x4d, 0xce, 0x90, 0x72, 0x2c,
    0x6d, 0x33, 0xd1, 0x8f, 0x0c, 0x52, 0xb0, 0xee,
    0x32, 0x6c, 0x8e, 0xd0, 0x53, 0x0d, 0xef, 0xb1,
    0xf0, 0xae, 0x4c, 0x12, 0x91, 0xcf, 0x2d, 0x73,
    0xca, 0x94, 0x76, 0x28, 0xab, 0xf5, 0x17, 0x49,
    0x08, 0x56, 0xb4, 0xea, 0x69, 0x37, 0xd5, 0x8b,
    0x57, 0x09, 0xeb, 0xb5, 0x36, 0x68, 0x8a, 0xd4,
    0x95, 0xcb, 0x29, 0x77, 0xf4, 0xaa, 0x48, 0x16,
    0xe9, 0xb7, 0x55, 0x0b, 0x88, 0xd6, 0x34, 0x6a,
    0x2b, 0x75, 0x97, 0xc9, 0x4a, 0x14, 0xf6, 0xa8,
    0x74, 0x2a, 0xc8, 0x96, 0x15, 0x4b, 0xa9, 0xf7,
    0xb6, 0xe8, 0x0a, 0x54, 0xd7, 0x89, 0x6b, 0x35,
};

uint8_t uart_frame_crc8(const uint8_t *data, size_t len)
{
    uint8_t crc = 0x00;
    while (len--) {
        crc = CRC8_TABLE[crc ^ *data++];
    }
    return crc;
}

/* -------------------------------------------------------------------------
 * Internal: append one byte to the output with escape encoding
 * ---------------------------------------------------------------------- */

static size_t write_escaped(uint8_t byte, uint8_t *out, size_t offset)
{
    if (byte == UART_FRAME_SOF || byte == UART_FRAME_EOF || byte == UART_FRAME_ESC) {
        out[offset++] = UART_FRAME_ESC;
        out[offset++] = byte ^ UART_FRAME_ESC_XOR;
    } else {
        out[offset++] = byte;
    }
    return offset;
}

/* -------------------------------------------------------------------------
 * Encoder
 * ---------------------------------------------------------------------- */

UartFrameResult uart_frame_encode(const uint8_t *payload, size_t payload_len,
                                  uint8_t *out, size_t *out_len)
{
    if (!payload || !out || !out_len || payload_len > UART_FRAME_MAX_PAYLOAD) {
        return UART_FRAME_ERR_ARG;
    }

    uint8_t crc    = uart_frame_crc8(payload, payload_len);
    size_t  offset = 0;

    out[offset++] = UART_FRAME_SOF;
    offset = write_escaped((uint8_t)payload_len, out, offset);

    for (size_t i = 0; i < payload_len; i++) {
        offset = write_escaped(payload[i], out, offset);
    }

    offset = write_escaped(crc, out, offset);
    out[offset++] = UART_FRAME_EOF;

    *out_len = offset;
    return UART_FRAME_OK;
}

/* -------------------------------------------------------------------------
 * Parser
 * ---------------------------------------------------------------------- */

UartFrameResult uart_frame_parser_init(UartFrameParser *parser,
                                       uint8_t *buf, size_t buf_size)
{
    if (!parser || !buf || buf_size == 0) {
        return UART_FRAME_ERR_ARG;
    }
    parser->payload_buf = buf;
    parser->buf_size    = buf_size;
    uart_frame_parser_reset(parser);
    return UART_FRAME_OK;
}

void uart_frame_parser_reset(UartFrameParser *parser)
{
    parser->payload_len  = 0;
    parser->expected_len = 0;
    parser->crc_received = 0;
    parser->crc_running  = 0;
    parser->state        = PARSER_STATE_IDLE;
    parser->escape_next  = false;
}

UartFrameResult uart_frame_feed(UartFrameParser *parser, uint8_t byte)
{
    /*
     * Delimiter bytes (SOF=0x7E, EOF=0x7F) are always meaningful at the
     * framing layer — unless the previous byte was an ESC (0x7D), in which
     * case this byte is payload that happened to look like a delimiter.
     */

    if (!parser->escape_next) {
        if (byte == UART_FRAME_SOF) {
            /* Start of a new frame — resets any in-progress frame. */
            uart_frame_parser_reset(parser);
            parser->state = PARSER_STATE_LEN;
            return UART_FRAME_PENDING;
        }

        if (byte == UART_FRAME_EOF) {
            /* EOF is only valid when we are waiting for it. */
            if (parser->state != PARSER_STATE_EOF) {
                /* Spurious EOF — resync. */
                uart_frame_parser_reset(parser);
                return UART_FRAME_PENDING;
            }
            /* Validate CRC and deliver the frame. */
            if (parser->crc_received != parser->crc_running) {
                uart_frame_parser_reset(parser);
                return UART_FRAME_ERR_CRC;
            }
            /* Do NOT reset the parser here — caller reads payload_buf /
             * payload_len, then calls uart_frame_parser_reset(). */
            parser->state = PARSER_STATE_IDLE;
            return UART_FRAME_COMPLETE;
        }

        if (byte == UART_FRAME_ESC) {
            parser->escape_next = true;
            return UART_FRAME_PENDING;
        }
    } else {
        /* Un-escape the byte. */
        byte ^= UART_FRAME_ESC_XOR;
        parser->escape_next = false;
    }

    /* ---- Process the (possibly un-escaped) data byte ---- */

    switch (parser->state) {
        case PARSER_STATE_IDLE:
            /* No SOF seen yet — discard. */
            break;

        case PARSER_STATE_LEN:
            parser->expected_len = byte;
            parser->payload_len  = 0;
            parser->crc_running  = 0;
            parser->state = (byte == 0) ? PARSER_STATE_CRC : PARSER_STATE_PAYLOAD;
            break;

        case PARSER_STATE_PAYLOAD:
            if (parser->payload_len >= parser->buf_size) {
                uart_frame_parser_reset(parser);
                return UART_FRAME_ERR_LEN;
            }
            parser->payload_buf[parser->payload_len] = byte;
            parser->crc_running = CRC8_TABLE[parser->crc_running ^ byte];
            parser->payload_len++;
            if (parser->payload_len == parser->expected_len) {
                parser->state = PARSER_STATE_CRC;
            }
            break;

        case PARSER_STATE_CRC:
            parser->crc_received = byte;
            parser->state = PARSER_STATE_EOF;
            break;

        case PARSER_STATE_EOF:
            /* We expected the raw EOF byte (0x7F) but got an escaped data byte.
             * This is a framing error. */
            uart_frame_parser_reset(parser);
            break;
    }

    return UART_FRAME_PENDING;
}
