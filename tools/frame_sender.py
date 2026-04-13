#!/usr/bin/env python3
"""
frame_sender.py — Build and send UART frames to a serial port.

Implements the same framing protocol as uart_frame.c:

  Frame: [SOF=0x7E] [LEN] [PAYLOAD...] [CRC8] [EOF=0x7F]
  Escaped bytes: 0x7E, 0x7F, 0x7D → ESC (0x7D), byte ^ 0x20

Usage
-----
  # Send a text string as a frame
  python frame_sender.py --port COM3 --baud 115200 --text "HELLO"

  # Send raw hex bytes
  python frame_sender.py --port COM3 --baud 115200 --hex "01 02 03 DE AD"

  # Show encoded frame without sending (dry-run)
  python frame_sender.py --hex "01 02 7E 7F 7D" --dry-run

  # Continuously send and receive frames
  python frame_sender.py --port COM3 --baud 115200 --text "PING" --loop 5
"""

import argparse
import struct
import time

# ---------------------------------------------------------------------------
# CRC-8/MAXIM (matches the C implementation)
# ---------------------------------------------------------------------------

CRC8_TABLE = [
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
]

SOF = 0x7E
EOF = 0x7F
ESC = 0x7D


def crc8(data: bytes) -> int:
    crc = 0
    for b in data:
        crc = CRC8_TABLE[crc ^ b]
    return crc


def escape_byte(b: int) -> bytes:
    if b in (SOF, EOF, ESC):
        return bytes([ESC, b ^ 0x20])
    return bytes([b])


def build_frame(payload: bytes) -> bytes:
    """Encode payload into a complete UART frame."""
    if len(payload) > 253:
        raise ValueError(f"Payload too long ({len(payload)} > 253 bytes)")

    crc = crc8(payload)
    frame = bytes([SOF])
    frame += escape_byte(len(payload))
    for b in payload:
        frame += escape_byte(b)
    frame += escape_byte(crc)
    frame += bytes([EOF])
    return frame


def decode_frame(frame: bytes) -> bytes:
    """Decode a complete raw frame (including SOF/EOF) back to payload.

    Raises ValueError on CRC mismatch or malformed frame.
    """
    if not frame or frame[0] != SOF or frame[-1] != EOF:
        raise ValueError("Missing SOF/EOF delimiters")

    # Decode escaped bytes from LEN onward (strip SOF and EOF)
    raw = []
    escaped = False
    for b in frame[1:-1]:
        if escaped:
            raw.append(b ^ 0x20)
            escaped = False
        elif b == ESC:
            escaped = True
        else:
            raw.append(b)

    if len(raw) < 2:
        raise ValueError("Frame too short")

    length = raw[0]
    payload = bytes(raw[1:1 + length])
    received_crc = raw[1 + length]

    expected_crc = crc8(payload)
    if received_crc != expected_crc:
        raise ValueError(f"CRC mismatch: got 0x{received_crc:02X}, expected 0x{expected_crc:02X}")

    return payload


def print_frame(frame: bytes, payload: bytes) -> None:
    print(f"  Payload ({len(payload)} bytes): {payload.hex(' ').upper()}")
    print(f"  CRC-8:                   0x{crc8(payload):02X}")
    print(f"  Encoded frame ({len(frame)} bytes): {frame.hex(' ').upper()}")


# ---------------------------------------------------------------------------
# CLI
# ---------------------------------------------------------------------------

def main():
    parser = argparse.ArgumentParser(description="Build and send UART frames")
    parser.add_argument("--port",  help="Serial port (e.g. COM3, /dev/ttyUSB0)")
    parser.add_argument("--baud",  type=int, default=115200)
    parser.add_argument("--text",  help="Payload as ASCII text")
    parser.add_argument("--hex",   help="Payload as hex string (e.g. '01 02 03')")
    parser.add_argument("--loop",  type=int, default=1, help="Number of frames to send")
    parser.add_argument("--delay", type=float, default=1.0, help="Delay between frames (seconds)")
    parser.add_argument("--dry-run", action="store_true", help="Print frame without sending")
    args = parser.parse_args()

    if args.text:
        payload = args.text.encode("ascii")
    elif args.hex:
        payload = bytes.fromhex(args.hex.replace(" ", ""))
    else:
        parser.error("Provide --text or --hex")

    frame = build_frame(payload)
    print_frame(frame, payload)

    if args.dry_run or not args.port:
        print("  (dry-run — not sending)")
        return

    try:
        import serial
    except ImportError:
        print("Install pyserial: pip install pyserial")
        return

    with serial.Serial(args.port, args.baud, timeout=1) as ser:
        for i in range(args.loop):
            ser.write(frame)
            print(f"  [{i+1}/{args.loop}] Sent {len(frame)} bytes to {args.port}")
            if i < args.loop - 1:
                time.sleep(args.delay)


if __name__ == "__main__":
    main()
