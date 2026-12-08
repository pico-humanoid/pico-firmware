"""TinyFrame receiver for the fixed 279-byte UART bench."""
from binascii import crc32
from struct import Struct


HEADER = Struct(">BHHB")
CRC = Struct(">I")
PAYLOAD_SIZE = 279
HEADER_SIZE = HEADER.size + CRC.size
FRAME_SIZE = HEADER_SIZE + PAYLOAD_SIZE + CRC.size
PATTERN = bytes(i & 0xFF for i in range(PAYLOAD_SIZE))


class Uart279Decoder:
    def __init__(self):
        self.pending = bytearray()
        self.bad_header = 0
        self.bad_payload = 0

    def feed(self, data):
        self.pending.extend(data)
        frames = []
        while True:
            start = self.pending.find(b"\x01")
            if start < 0:
                self.pending.clear()
                return frames
            del self.pending[:start]
            if len(self.pending) < HEADER_SIZE:
                return frames
            _, frame_id, size, kind = HEADER.unpack_from(self.pending)
            head_crc = CRC.unpack_from(self.pending, HEADER.size)[0]
            if head_crc != crc32(self.pending[:HEADER.size]) or size != PAYLOAD_SIZE or kind != 1:
                self.bad_header += 1
                del self.pending[0]
                continue
            if len(self.pending) < FRAME_SIZE:
                return frames
            payload = bytes(self.pending[HEADER_SIZE:FRAME_SIZE - CRC.size])
            data_crc = CRC.unpack_from(self.pending, FRAME_SIZE - CRC.size)[0]
            if data_crc != crc32(payload):
                self.bad_payload += 1
                del self.pending[0]
                continue
            frames.append((frame_id, payload))
            del self.pending[:FRAME_SIZE]
