"""Host-side wire helpers for the physical MCU bench."""
from binascii import crc32
from struct import pack, unpack_from

from uart279_protocol import CRC, HEADER


def mit_position_frame(angle, frame_id):
    position = round((angle + 12.57) / 25.14 * 65535)
    payload = pack(">I5H", 1, round(6 / 500 * 65535), round(0.9 / 5 * 65535), position, 32768, 32768)
    header = HEADER.pack(1, frame_id, len(payload), 2)
    return header + CRC.pack(crc32(header)) + payload + CRC.pack(crc32(payload))


def first_position(payload):
    if payload[:4] != b"\xff\xff\xff\xff":
        return None
    code = unpack_from(">H", payload, 23)[0]
    if 1 <= code <= 65534:
        return (code - 1) / 65533 * 25.14 - 12.57
    return None
