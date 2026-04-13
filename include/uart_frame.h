/**
 * @file uart_frame.h
 * @brief UART framing layer: encode and parse length-prefixed frames with CRC-8.
 *
 * Frame format
 * ============
 *
 *   [SOF] [LEN] [PAYLOAD ... (LEN bytes)] [CRC8] [EOF]
 *
 *   SOF  = 0x7E  (Start Of Frame)
 *   EOF  = 0x7F  (End Of Frame)
 *   LEN  = 1 byte — number of payload bytes (0–253 after encoding)
 *   CRC8 = CRC-8/MAXIM over the raw payload bytes
 *
 * Byte stuffing (escape encoding)
 * ================================
 * SOF, EOF, and the escape byte (ESC = 0x7D) are special.  If any of these
 * values appear inside the payload, they are escaped:
 *
 *   raw byte B  →  ESC, (B ^ 0x20)
 *
 * This keeps the framing unambiguous while allowing arbitrary binary payloads.
 *
 * Usage example
 * =============
 *
 *   // Transmit side
 *   uint8_t frame[UART_FRAME_MAX_ENCODED];
 *   size_t frame_len;
 *   uart_frame_encode(payload, payload_len, frame, &frame_len);
 *   // write frame[0..frame_len-1] to UART
 *
 *   // Receive side (feed bytes one at a time, e.g. from an ISR)
 *   UartFrameParser parser;
 *   uint8_t rx_payload[UART_FRAME_MAX_PAYLOAD];
 *   uart_frame_parser_init(&parser, rx_payload, sizeof(rx_payload));
 *
 *   UartFrameResult result = uart_frame_feed(&parser, rx_byte);
 *   if (result == UART_FRAME_COMPLETE) {
 *       process(rx_payload, parser.payload_len);
 *       uart_frame_parser_reset(&parser);
 *   }
 */

#ifndef UART_FRAME_H
#define UART_FRAME_H

#include <stddef.h>
#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* -------------------------------------------------------------------------
 * Constants
 * ---------------------------------------------------------------------- */

#define UART_FRAME_SOF          0x7Eu   /**< Start of frame delimiter */
#define UART_FRAME_EOF          0x7Fu   /**< End of frame delimiter   */
#define UART_FRAME_ESC          0x7Du   /**< Escape byte              */
#define UART_FRAME_ESC_XOR      0x20u   /**< XOR mask applied after ESC */

#define UART_FRAME_MAX_PAYLOAD  253u    /**< Max raw payload bytes    */

/** Worst-case encoded frame size: SOF + LEN + (2 * payload) + CRC + EOF */
#define UART_FRAME_MAX_ENCODED  (1 + 1 + (2 * UART_FRAME_MAX_PAYLOAD) + 1 + 1)

/* -------------------------------------------------------------------------
 * Return codes
 * ---------------------------------------------------------------------- */

typedef enum {
    UART_FRAME_OK       = 0,  /**< Operation succeeded              */
    UART_FRAME_COMPLETE = 1,  /**< A complete valid frame received  */
    UART_FRAME_PENDING  = 2,  /**< Byte consumed, frame incomplete  */
    UART_FRAME_ERR_CRC  = 3,  /**< Frame received but CRC mismatch */
    UART_FRAME_ERR_LEN  = 4,  /**< Payload overflowed output buffer */
    UART_FRAME_ERR_ARG  = 5,  /**< Invalid argument (NULL, 0 size)  */
} UartFrameResult;

/* -------------------------------------------------------------------------
 * Parser state machine
 * ---------------------------------------------------------------------- */

typedef enum {
    PARSER_STATE_IDLE,        /**< Waiting for SOF          */
    PARSER_STATE_LEN,         /**< Waiting for length byte  */
    PARSER_STATE_PAYLOAD,     /**< Reading payload bytes    */
    PARSER_STATE_CRC,         /**< Waiting for CRC byte     */
    PARSER_STATE_EOF,         /**< Waiting for EOF byte     */
} ParserState;

typedef struct {
    uint8_t      *payload_buf;  /**< Output buffer supplied by the caller */
    size_t        buf_size;     /**< Size of payload_buf                  */
    size_t        payload_len;  /**< Bytes received so far / final length */
    size_t        expected_len; /**< LEN byte from the incoming frame     */
    uint8_t       crc_received; /**< CRC byte from the incoming frame     */
    uint8_t       crc_running;  /**< CRC accumulated over payload         */
    ParserState   state;        /**< Current state machine state          */
    bool          escape_next;  /**< Next byte should be un-escaped       */
} UartFrameParser;

/* -------------------------------------------------------------------------
 * Encoder
 * ---------------------------------------------------------------------- */

/**
 * Encode a payload into a complete UART frame.
 *
 * @param payload     Raw payload bytes.
 * @param payload_len Number of payload bytes (0 to UART_FRAME_MAX_PAYLOAD).
 * @param out         Output buffer. Must be at least UART_FRAME_MAX_ENCODED bytes.
 * @param out_len     Set to the number of bytes written to out.
 * @return UART_FRAME_OK or UART_FRAME_ERR_ARG.
 */
UartFrameResult uart_frame_encode(const uint8_t *payload, size_t payload_len,
                                  uint8_t *out, size_t *out_len);

/* -------------------------------------------------------------------------
 * Parser
 * ---------------------------------------------------------------------- */

/**
 * Initialise (or reset) a parser.
 *
 * @param parser   Parser handle.
 * @param buf      Buffer to receive decoded payload bytes.
 * @param buf_size Size of buf in bytes (>= expected max payload).
 * @return UART_FRAME_OK or UART_FRAME_ERR_ARG.
 */
UartFrameResult uart_frame_parser_init(UartFrameParser *parser,
                                       uint8_t *buf, size_t buf_size);

/**
 * Reset the parser to the IDLE state (e.g. after a complete frame or error).
 */
void uart_frame_parser_reset(UartFrameParser *parser);

/**
 * Feed one received byte into the parser.
 *
 * Call this for every byte arriving on the UART (from an ISR or a read loop).
 *
 * @return UART_FRAME_COMPLETE — a full, valid frame is in parser->payload_buf
 *                               (parser->payload_len bytes).
 *         UART_FRAME_PENDING  — byte consumed, frame not yet complete.
 *         UART_FRAME_ERR_CRC  — frame finished but CRC failed; payload discarded.
 *         UART_FRAME_ERR_LEN  — payload exceeds buffer; frame discarded.
 */
UartFrameResult uart_frame_feed(UartFrameParser *parser, uint8_t byte);

/* -------------------------------------------------------------------------
 * CRC-8/MAXIM utility (also useful standalone)
 * ---------------------------------------------------------------------- */

/** Compute CRC-8/MAXIM over data[0..len-1]. */
uint8_t uart_frame_crc8(const uint8_t *data, size_t len);

#ifdef __cplusplus
}
#endif

#endif /* UART_FRAME_H */
