# uart-frame-parser

UART framing layer in C: encodes and parses length-prefixed binary frames with CRC-8 and escape encoding.  
Designed for embedded firmware but fully testable on a host without hardware.

---

## Frame format

```
[SOF=0x7E] [LEN] [PAYLOAD ... (LEN bytes)] [CRC8] [EOF=0x7F]
```

| Field | Value | Notes |
|---|---|---|
| SOF | `0x7E` | Start of frame delimiter |
| LEN | 1 byte | Number of raw payload bytes (0–253) |
| PAYLOAD | 0–253 bytes | Application data |
| CRC8 | 1 byte | CRC-8/MAXIM over raw payload |
| EOF | `0x7F` | End of frame delimiter |

### Byte stuffing

SOF (`0x7E`), EOF (`0x7F`), and ESC (`0x7D`) inside the payload are escaped:

```
raw byte B  →  0x7D, (B ^ 0x20)
```

This keeps framing unambiguous for arbitrary binary payloads.  
A new SOF always resets the parser — this provides automatic resync after garbled data.

---

## Features

- Encoder: payload → complete frame with escape encoding and CRC
- Parser: state machine, feeds one byte at a time (ISR-friendly)
- CRC-8/MAXIM via lookup table (fast on 8-bit and 32-bit MCUs)
- Automatic resync on unexpected SOF (handles line noise / dropped bytes)
- No dynamic allocation
- Python tool for sending test frames to real hardware via serial port

---

## File structure

```
uart-frame-parser/
├── include/
│   └── uart_frame.h         # Public API
├── src/
│   └── uart_frame.c         # Encoder, parser, CRC-8 LUT
├── test/
│   └── test_uart_frame.c    # Host-side unit tests
├── tools/
│   └── frame_sender.py      # Python test sender (uses pyserial)
└── Makefile
```

---

## Build and test

Requires GCC (or any C99 compiler).  
On Windows: use [MSYS2/MinGW](https://www.msys2.org/), WSL, or the MinGW bundled with CodeBlocks / CLion.

```bash
make test
# Expected: All tests passed. (29/29)
```

---

## API overview

```c
// Encode a payload into a UART frame
UartFrameResult uart_frame_encode(const uint8_t *payload, size_t payload_len,
                                  uint8_t *out, size_t *out_len);

// Initialise a parser (call once, or after a complete frame)
UartFrameResult uart_frame_parser_init(UartFrameParser *parser,
                                       uint8_t *buf, size_t buf_size);
void uart_frame_parser_reset(UartFrameParser *parser);

// Feed one byte — call from ISR or read loop
UartFrameResult uart_frame_feed(UartFrameParser *parser, uint8_t byte);
// Returns:
//   UART_FRAME_COMPLETE  — full valid frame in parser->payload_buf
//   UART_FRAME_PENDING   — more bytes needed
//   UART_FRAME_ERR_CRC   — frame received but CRC mismatch
//   UART_FRAME_ERR_LEN   — payload overflowed buffer

// CRC utility (also available standalone)
uint8_t uart_frame_crc8(const uint8_t *data, size_t len);
```

---

## Typical embedded usage

```c
// main.c — receive UART frames

static uint8_t   rx_storage[256];
static RingBuffer uart_rb;           // from embedded-ring-buffer-library

static uint8_t        frame_buf[UART_FRAME_MAX_PAYLOAD];
static UartFrameParser frame_parser;

void init(void) {
    ring_buffer_init(&uart_rb, rx_storage, sizeof(rx_storage), false);
    uart_frame_parser_init(&frame_parser, frame_buf, sizeof(frame_buf));
}

// UART ISR — writes raw bytes to ring buffer
void USART2_IRQHandler(void) {
    if (USART2->SR & USART_SR_RXNE) {
        ring_buffer_write_byte(&uart_rb, (uint8_t)(USART2->DR & 0xFF));
    }
}

// Main loop — drains ring buffer and feeds parser
void process_uart(void) {
    uint8_t byte;
    while (ring_buffer_read_byte(&uart_rb, &byte) == RB_OK) {
        UartFrameResult r = uart_frame_feed(&frame_parser, byte);
        if (r == UART_FRAME_COMPLETE) {
            handle_frame(frame_buf, frame_parser.payload_len);
            uart_frame_parser_reset(&frame_parser);
        }
    }
}
```

---

## Python test sender

Send a frame to a real MCU over serial:

```bash
pip install pyserial

# Send text payload
python tools/frame_sender.py --port COM3 --baud 115200 --text "PING"

# Send raw bytes
python tools/frame_sender.py --port /dev/ttyUSB0 --baud 115200 --hex "01 02 03"

# Dry-run: show encoded frame without sending
python tools/frame_sender.py --hex "01 7E 7F 7D 02" --dry-run
```

Example dry-run output:
```
  Payload (5 bytes): 01 7E 7F 7D 02
  CRC-8:             0x??
  Encoded frame (12 bytes): 7E 05 01 7D 5E 7D 5F 7D 4D 02 ?? 7F
```

---

## Limitations

- Payload limited to 253 bytes (single LEN byte, 255 - SOF overhead)
- Single-byte LEN field — extend to 2 bytes if larger payloads are needed
- Parser is not thread-safe; protect with a mutex in multi-threaded RTOS contexts

---

## What it demonstrates

- Binary framing protocol design (delimiters, length prefix, CRC)
- Byte stuffing / escape encoding for binary-safe transport
- CRC-8 computation using a pre-computed lookup table
- State machine parser pattern suitable for ISR-driven UART receive
- Test-first approach: logic is fully testable without hardware
