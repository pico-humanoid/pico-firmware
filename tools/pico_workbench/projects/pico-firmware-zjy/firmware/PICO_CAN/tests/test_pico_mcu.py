"""Exercise real firmware bytes. Add --sdk to also use pico_py.mcu on both ends."""
from binascii import crc32
from math import isclose
from struct import pack, unpack_from
from subprocess import check_output
import sys

# encode_mit_frame(encode_mit_payload(...)) from pico-packages f5757eb6bb12.
SPARSE = bytes.fromhex('01123400180273e22067000000820000000080008000800000620f5c7bed84ec7c926bd63113')
NEUTRAL = bytes.fromhex('00000000800080008000')


def command(mask, records, kind=2, seq=17):
    payload = pack('>I', mask) + records
    header = pack('>BHHB', 1, seq, len(payload), kind)
    return header + pack('>I', crc32(header)) + payload + pack('>I', crc32(payload))


def batches(program, wire, split=0, gap=0):
    text = check_output([program, 'rx', str(split), str(gap)], input=wire).decode()
    return [list(map(float, line.split())) for line in text.splitlines()]


def test_commands(program):
    sparse, = batches(program, SPARSE, 9, 3)
    assert sparse[:3] == [0x41, 100, 1] and sparse[8] == 7
    for got, want in zip(sparse[3:8] + sparse[9:], [0]*5 + [.75, .3, -.4, .5, -.375]):
        assert isclose(got, want, abs_tol=.004), (got, want)
    seven = command(0xfe, NEUTRAL * 7)
    full = command(0x7ffe, NEUTRAL * 14)
    assert [b[0] for b in batches(program, seven + full)] == [0x7f, 0x3fff]
    assert not batches(program, SPARSE, 9, 21)  # partial frame timed out
    for bad in (SPARSE[:7], SPARSE[:-5], bytes([1, 0, 0, 255, 255, 2]) + bytes(4),
                SPARSE[:6]+bytes(4)+SPARSE[10:], SPARSE[:-1]+bytes([SPARSE[-1] ^ 1]),
                command(2, NEUTRAL, kind=1), command(1, NEUTRAL), command(1 << 15, NEUTRAL),
                command(0x82, NEUTRAL), command(0, b'')):
        assert batches(program, b'noise' + bad + SPARSE) == [sparse], bad.hex()


def test_telemetry(wire, confirmed):
    data = []
    start = 0
    while start < len(wire):
        sof, seq, length, kind, head_crc = unpack_from('>BHHBI', wire, start)
        assert sof == kind == 1 and seq == 0x8000 | ((len(data)-1) & 0x7fff)
        assert crc32(wire[start:start+6]) == head_crc
        payload = wire[start+10:start+10+length]
        assert crc32(payload) == unpack_from('>I', wire, start+10+length)[0]
        mask, = unpack_from('>I', payload)
        assert length == 23 + 8 * mask.bit_count()
        data.append(payload)
        start += length + 14
    assert [unpack_from('>I', p)[0] for p in data] == [0xfe, 0x7ffe, 0x80, 0, 0]
    status = [p[22] for p in data]
    board = 0xd0 | (0x08 if confirmed else 0)
    assert status == [board | 4, board | 4, board, board, 0]
    assert all(p[18:22] == bytes(4) for p in data)
    assert data[-1] == bytes(23) and data[2][11:18] == bytes(7)
    assert data[0][9:11] == bytes.fromhex('2135') and data[0][14] == 78
    assert data[0][16:18] == bytes.fromhex('1234')
    assert data[0][23+7] == 2 and data[0][-1] == (0x21 << 2 | 2)
    assert bool(unpack_from('>H', data[0], 6)[0]) == confirmed
    return data


def test_sdk(program, confirmed, wire, expected_payloads):
    from pico_py.mcu import MitCommand, OutOfRange
    from pico_py.mcu.payload import decode_payload, encode_mit_payload
    from pico_py.mcu.tinyframe import TinyFrameFramer, encode_mit_frame

    cmds = {7: MitCommand(.75, .3, -.4, .5, -.375, True), 1: MitCommand(valid=True)}
    assert encode_mit_frame(encode_mit_payload(cmds), frame_id=0x1234) == SPARSE
    for ids in ([1, 7, 14], range(1, 8), range(1, 15)):
        cmds = {i: MitCommand(valid=True) for i in ids}
        frame = encode_mit_frame(encode_mit_payload(cmds), frame_id=22)
        batch, = batches(program, frame)
        assert batch[0] == sum(1 << (i-1) for i in ids) and batch[2::6] == list(ids)
    framer = TinyFrameFramer()
    payloads = [p for i in range(0, len(wire), 7) for p in framer.feed(wire[i:i+7])]
    assert payloads == expected_payloads
    first, full, partial, old_bms, stale = map(decode_payload, payloads)
    assert [i for i, m in enumerate(first.motor) if m.valid] == list(range(1, 8))
    assert full.motor[14].valid and not partial.motor[1].valid and partial.motor[7].valid
    assert first.motor[7].state == 2 and first.motor[7].error == 0x21
    assert abs(first.motor[1].position) < .001 and abs(first.motor[4].torque) < .003
    battery, board = first.battery, first.board
    assert battery.valid and battery.soc == 78 and battery.protection == 0x1234
    assert abs(battery.voltage - 52) < .16 and abs(battery.current + 2.25) < .001
    assert abs(battery.temperature - 33) < .51
    assert board.valid == confirmed and board.state == 0xd and board.error == 0x2135
    assert abs(board.input_voltage - 52) < .1 and abs(board.motor_voltage - 50) < .16
    assert abs(board.temperature - 38) < .51
    if confirmed:
        assert abs(board.current - 12.34) < .001
    else:
        assert board.current is OutOfRange.BELOW
    assert not first.remote.valid and not partial.battery.valid and not old_bms.battery.valid
    assert not stale.board.valid and not stale.battery.valid and not any(m.valid for m in stale.motor)


if __name__ == '__main__':
    executable, option = sys.argv[1:3]
    enabled = bool(int(option))
    test_commands(executable)
    wire_bytes = check_output([executable, 'tx'])
    frames = test_telemetry(wire_bytes, enabled)
    if '--sdk' in sys.argv[3:]:
        test_sdk(executable, enabled, wire_bytes, frames)
    print('pico_py MCU command and telemetry frames passed', '(SDK)' if '--sdk' in sys.argv else '(offline)')
