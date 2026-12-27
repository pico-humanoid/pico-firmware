"""Robot14 v1 binary link. No Tk, reset, flash, or CAN access in this module.

Session tokens reject accidental stale/cross-firmware commands, NOT an auth layer.
The board remains the authoritative safety/phase owner. Host acceptance != motion.
"""
import csv
import math
import json
import queue
import secrets
import struct
import sys
import threading
import time
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path

HELLO, ENABLE, SET, PING, STOP, DISABLE, SELECT, MODE, KEEP_DAMPING = range(1, 10)
INFO, ACK, STATE, NODE, FSM = 0x81, 0x82, 0x90, 0x91, 0x92
SET_KD, KD_REPORT = 10, 0x93
RATE_REPORT = 0x94
DUAL_RATE_REPORT = 0x96
RATE_DATA = struct.Struct('<HH18I')
ACTIVITY_REPORT = 0x95
ACTIVITY_DATA = struct.Struct('<6IH4B')
ACTIVITY_DMA_FAULT, ACTIVITY_CEL_SATURATED = 1, 2
KD_DATA = struct.Struct('<H')  # Group damping preset, in thousandths.
SIGNATURE = 0x14A20C03
HEADER = struct.Struct('<2sBBHII')
INFO_DATA = struct.Struct('<I12sIIHH')
NODE_DATA = struct.Struct('<8Biiih5hHHIIH')
STATE_DATA = struct.Struct('<IBH7I15I')
FSM_DATA = struct.Struct('<4B2HB')
DIAGNOSTIC = 0x8F
ACK_RETIRED = 2  # Damping takeover or group disarm superseded the command.
DIAGNOSTIC_DATA = struct.Struct('<4BHHh')
# motor_network.h: MOTOR_STOP_* and robot_link.c: SET_REASON_* are distinct.
STOP_REASONS = ('UNKNOWN', 'FEEDBACK_AGE', 'COMMAND_AGE', 'EFFORT', 'HANDSHAKE',
                'MOTOR_FAULT', 'SET_REJECT', 'TRANSPORT', 'REQUEST', 'CAN_FATAL',
                'NEW_SESSION', 'HOST_LEASE', 'FSM_TIMEOUT', 'RC_SIGNAL')
SET_REASONS = ('OK', 'SIZE', 'MASK', 'LATCHED', 'COMMAND', 'PHASE', 'HANDSHAKE',
               'NOT_SEEN', 'AGE', 'EFFORT', 'APPLY')
STANDBY, DAMPING, DEBUG = 1, 2, 3
FSM_NAMES = ('SELF_CHECK', 'ZERO_TORQUE', 'DAMPING', 'DEBUG_RESERVED', 'FAULT_LOCKED')
MODE_LABELS = {STANDBY: '零力矩待机', DAMPING: '整组阻尼', DEBUG: '逐台调试'}
FSM_FRESH = .5
PHASES = ('IDLE', 'STOP_WAIT', 'MODE_WRITE', 'MODE_QUERY', 'MODE_WAIT',
          'WD_WRITE', 'WD_QUERY', 'WD_WAIT', 'ZERO', 'ENABLE', 'ENABLE_WAIT', 'ACTIVE', 'FAULT')
ZERO = (0, 0, 0, 0, 0)
CAPS = ((-12.57, 12.57), (-1, 1), (-1, 1), (0, 5), (0, 1))
BUS_IDS = {2: range(1, 8), 3: range(8, 15)}
CAN2_MASK = 0x007f
ALL_MASK = 0x3fff
MOTOR_BITRATE = 1_000_000
# Allow for snapshot skew around the 1 Mbit/s extended DLC8 frame limit.
MAX_FRAMES_PER_SEC = 8000
# Zero-target frame sizes with intermission, from docs/CAN2_Rate_Test.md.
ZERO_TX_BITS, ZERO_RX_BITS = 148.43, 140.17


def topology(motor_id):
    if not 1 <= motor_id <= 14:
        raise ValueError('电机 ID 必须为 1–14')
    return (2 if motor_id <= 7 else 3), ('RS00' if motor_id in (1, 2, 3, 8, 9, 10) else 'RS10P')


def crc(data):
    value = 0xffff
    for byte in data:
        value ^= byte << 8
        for _ in range(8):
            value = ((value << 1) ^ (0x1021 if value & 0x8000 else 0)) & 0xffff
    return value


def packet(kind, seq=0, token=0, data=b''):
    if len(data) > 160:
        raise ValueError('超长 Robot14 帧')
    raw = HEADER.pack(b'R4', 1, kind, len(data), seq, token) + data
    return raw + struct.pack('<H', crc(raw))


class Parser:
    def __init__(self):
        self.buffer = bytearray()
        self.bad = 0
        self.started = 0

    def feed(self, raw, now=None):
        now = time.monotonic() if now is None else now
        if self.buffer and now - self.started > .05:
            self.buffer.clear()
            self.bad += 1
        if not self.buffer:
            self.started = now
        self.buffer.extend(raw)
        frames = []
        while len(self.buffer) >= 2:
            if self.buffer[:2] != b'R4' or (len(self.buffer) >= 3 and self.buffer[2] != 1):
                del self.buffer[0]
                continue
            if len(self.buffer) < 14:
                break
            _, _, kind, size, seq, token = HEADER.unpack_from(self.buffer)
            if size > 160:
                self.bad += 1
                del self.buffer[0]
                continue
            total = size + 16
            if len(self.buffer) < total:
                break
            if crc(self.buffer[:total - 2]) != struct.unpack_from('<H', self.buffer, total - 2)[0]:
                self.bad += 1
                del self.buffer[0]
                continue
            frames.append((kind, seq, token, bytes(self.buffer[14:total - 2])))
            del self.buffer[:total]
            self.started = now
        return frames


def enable_seconds(value):
    seconds = float(value)
    if not 1 <= seconds <= 60:
        raise ValueError('本次使能时长必须为 1–60 秒，到时自动请求该电机停机')
    return seconds


def target(values):
    if len(values) != 5:
        raise ValueError('需要 p / v / τ / Kp / Kd 五项')
    floats = tuple(float(v) for v in values)
    if any(not math.isfinite(v) or not lo <= v <= hi for v, (lo, hi) in zip(floats, CAPS)):
        raise ValueError('超出整机调试限幅：p ±12.57 rad，v ±1 rad/s，τ ±1 Nm，Kp 0–5，Kd 0–1')
    return tuple(round(v * 1000) for v in floats)


def batch(targets):
    mask = sum(1 << (i - 1) for i in targets)
    return struct.pack('<H', mask) + b''.join(struct.pack('<5h', *targets[i]) for i in sorted(targets))


def decode_node(data, stamp, now):
    if len(data) != NODE_DATA.size:
        raise ValueError('Robot14 节点数据长度不匹配')
    a = NODE_DATA.unpack(data)
    motor_id, bus, model, phase, flags, mode, faults, _ = a[:8]
    expected_bus, expected_model = topology(motor_id)
    if bus != expected_bus or model != (0 if expected_model == 'RS00' else 1) or phase >= len(PHASES):
        raise ValueError('Robot14 固定拓扑 / 状态不匹配')
    return dict(id=motor_id, bus=bus, model=expected_model, phase=PHASES[phase], flags=flags,
                mode=mode, faults=faults, p=a[8]/1000, v=a[9]/1000, t=a[10]/1000,
                temp=a[11]/10, target=tuple(a[12:17]), fb_age=a[17], p_age=a[18],
                fault_word=a[19], warning_word=a[20], v_age=a[21], stamp=stamp, received=now)


def fresh(node, now, active=False):
    if not node or now - node['received'] > .3:
        return False
    if active:
        return node['phase'] == 'ACTIVE' and node['flags'] & 4 and node['fb_age'] + (now-node['received'])*1000 <= 100
    return node['flags'] & 3 == 3 and node['p_age'] + (now-node['received'])*1000 <= 300 and node['v_age'] + (now-node['received'])*1000 <= 300


def mode_allowed(fsm, mode, requested):
    if mode not in MODE_LABELS or not fsm or fsm['state'] in ('SELF_CHECK', 'FAULT_LOCKED'):
        return False
    if mode == STANDBY:
        return requested != STANDBY  # Explicit disarm also works in boot standby.
    return (not fsm.get('rc_owns_modes') and not requested and
            not fsm['pending'] and fsm['state'] != FSM_NAMES[mode])


def manual_allowed(fsm, requested):
    return not requested and (fsm is None or (not fsm['pending'] and
                              fsm['state'] in ('ZERO_TORQUE', 'DEBUG_RESERVED')))


def idle_ready(node, now):
    return (fresh(node, now) and node['phase'] == 'IDLE' and not node['faults']
            and not node['fault_word'] and math.isfinite(node['v']))


def enable_ready(node, now, fsm):
    """Use the same admission rule for single, group and queued ENABLE."""
    if not idle_ready(node, now):
        return False
    if fsm:
        if fsm['pending'] or not (fsm['members'] & (1 << (node['id'] - 1))):
            return False
        if fsm['state'] == 'DEBUG_RESERVED':
            return True
        if fsm['state'] != 'ZERO_TORQUE' or fsm.get('rc_owns_modes'):
            return False
    return abs(node['v']) <= .1


def kd_ready(fsm, nodes, now):
    # Configuration is allowed in RC standby too. Never require CAN3 on FSM7.
    if (not fsm or fsm['state'] != 'ZERO_TORQUE' or fsm['pending'] or
            fsm['members'] not in (CAN2_MASK, ALL_MASK)):
        return False
    return all(idle_ready(nodes.get(mid), now)
               for mid in range(1, 15) if fsm['members'] & (1 << (mid - 1)))


def active_mask(fsm, nodes, now, bus):
    """Only count feedback for running drives. Idle reads share the RX counter."""
    if (not fsm or fsm['state'] not in ('DEBUG_RESERVED', 'DAMPING') or fsm['pending'] or
            fsm['members'] not in (CAN2_MASK, ALL_MASK) or bus not in BUS_IDS or
            (bus == 3 and fsm['members'] != ALL_MASK)):
        return 0
    # The NODE sweep takes 140 ms. Check its age independently of the
    # feedback age reported by the MCU at the time of that NODE sample.
    return sum(1 << bit for bit, mid in enumerate(BUS_IDS[bus])
               if (n := nodes.get(mid)) and n['phase'] == 'ACTIVE' and n['mode'] == 2
               and n['flags'] & 4 and not (n['faults'] or n['fault_word'])
               and n['fb_age'] <= 100 and now - n['received'] <= .35)


def _window_ms(first, last):
    """Board timestamps and cumulative counters wrap as unsigned 32-bit values."""
    dt = (last['stamp'] - first['stamp']) & 0xffffffff
    return dt if 100 <= dt <= 1500 else None


def _frame_rates(first, last, ms):
    return [((b - a) & 0xffffffff) * 1000 / ms for a, b in zip(first, last)]


def can_window(first, last, neutral, bus=2):
    """Rates from board timestamps. Occupancy includes the 3-bit intermission."""
    dt = _window_ms(first, last)
    if not dt:
        return None
    rx, tx = _frame_rates(first['can'][bus - 1][:2], last['can'][bus - 1][:2], dt)
    if rx + tx > MAX_FRAMES_PER_SEC:
        return None  # Counter reset or inconsistent snapshot.
    # Only CAN2 has a measured zero-target frame-size distribution.
    if bus == 2 and neutral:
        fraction = (tx * ZERO_TX_BITS + rx * ZERO_RX_BITS) / MOTOR_BITRATE
        load = f'约 {fraction:.1%}（零目标估算）'
    else:
        scale = (rx + tx) * 100 / MOTOR_BITRATE
        load = f'{scale * 131:.1f}–{scale * 160:.1f}%（帧长估算范围）'
    return tx, rx, load


def activity_window(first, last):
    """Compute CAN2 busy time from G474 ACT counters, independent of frame counts."""
    if not first or not last or (first['flags'] | last['flags']) & ACTIVITY_DMA_FAULT:
        return None
    dt = _window_ms(first, last)
    if not dt or any(first[k] != last[k] for k in ('gaps', 'invalid')):
        return None
    idle, rx, tx = ((last[k] - first[k]) & 0xffffffff for k in ('idle', 'rx', 'tx'))
    total = idle + rx + tx
    # 160 MHz / 3989. Reject stopped DMA, lost wraps and counter resets.
    hz = total * 1000 / dt
    if not 38000 <= hz <= 42000:
        return None
    return dict(mean=100 * (tx + rx) / total, tx=100 * tx / total, rx=100 * rx / total,
                samples=total, hz=hz, ms=dt)


@dataclass(frozen=True)
class MotorBusSample:
    """Join optional reports only with the STATE from the same board tick."""
    health: dict
    rate: dict | None
    activity: dict | None
    neutral: bool
    active: int

    @property
    def hz(self):
        return self.rate['hz'] if self.rate else None

    def feedback_hz(self, previous):
        if not self.rate or self.hz != previous.hz or self.active != previous.active:
            return None
        ms = _window_ms(previous.health, self.health)
        if not ms:
            return None
        rates = _frame_rates(previous.rate['rx'], self.rate['rx'], ms)
        # Reject counter resets independently of the aggregate bus counters.
        if sum(rates) > MAX_FRAMES_PER_SEC:
            return None
        return [hz if self.active & (1 << bit) else None for bit, hz in enumerate(rates)]


def can_sample(health, rate, activity, fsm, nodes, now, bus=2):
    active = 0
    if (rate and rate['stamp'] == health['stamp'] and rate.get('bus', 2) == bus
            and not health.get('latched')):
        active = active_mask(fsm, nodes, now, bus)
    if activity and (bus != 2 or activity['stamp'] != health['stamp']):
        activity = None
    neutral = bus == 2 and active == CAN2_MASK and all(nodes[i]['target'] == ZERO for i in BUS_IDS[bus])
    return MotorBusSample(health, rate if active else None, activity, neutral, active)


@dataclass
class KdRequest:
    """One ACK followed by a matching readback in thousandths of Kd."""
    seq: int
    value: int
    sent: float
    accepted: bool = False


@dataclass
class ModeRequest:
    mode: int
    seq: int
    sent: float
    must_stop_on_rejection: bool
    accepted: bool = False


class Controller:
    """Deterministic serial-owner state machine; caller must use only one thread."""
    def __init__(self, now, nonce=None):
        self.nonce = nonce or secrets.randbits(32) or 1
        self.token = 0
        self.seq = 0
        self.started = self.last_rx = self.ui_ms = now
        self.next_hello = self.next_ping = self.next_set = now
        self.nodes = {}
        self.targets = {}
        self.pending = {}
        self.deadlines = {}
        self.stopping = {}
        self.outbox = []
        self.events = []
        self.latched = False
        self.info = None
        self.fsm = self.mode_request = None
        self.fsm_rx = self.health_rx = float('-inf')
        self.kd_rx = float('-inf')
        self.kd_request = None
        self.damping = False
        self.next_keep = now

    @property
    def owns(self):
        return bool(self.targets or self.pending or self.stopping or self.mode_request or self.damping)

    def send(self, kind, data=b'', track=None, now=0):
        self.seq = (self.seq + 1) & 0xffffffff or 1
        self.outbox.append(packet(kind, self.seq, self.token, data))
        if track is not None:
            self.pending[self.seq] = (kind, track, now)
        return self.seq

    def clear_controls(self):
        if self.kd_request:
            self.finish_kd()
        self.targets.clear()
        self.pending.clear()
        self.deadlines.clear()
        self.stopping.clear()
        self.mode_request = None
        self.damping = False
        self.outbox.clear()

    def retire_controls(self, disarming=False):
        # A queued STOP or explicit standby request must survive a handover.
        if self.latched or not self.owns:
            return
        if self.mode_request and self.mode_request.mode == STANDBY:
            return
        if not disarming and (self.mode_request or self.damping):
            return
        if self.mode_request:
            self.events.append(('mode_request', None))
        self.clear_controls()
        self.events.append(('message', '板端已撤销原控制，工作台停止发送旧目标和续约。'))

    def stop(self, reason):
        self.clear_controls()
        self.latched = True
        self.send(STOP)
        self.events.append(('mode_request', None))
        self.events.append(('message', reason + '；已请求全部锁存停机，等待板端确认。'))

    def set_kd(self, milli, now):
        if type(milli) is not int or not 0 <= milli <= 800 or milli % 50:
            raise ValueError('整组阻尼 Kd 范围为 0.00–0.80，步长 0.05')
        if (not self.token or self.latched or self.owns or self.kd_request or
                now - min(self.kd_rx, self.fsm_rx, self.health_rx) > FSM_FRESH or
                not kd_ready(self.fsm, self.nodes, now)):
            raise ValueError('请在零力矩待机时等待全组 IDLE、反馈有效和板端 Kd 回读')
        seq = self.send(SET_KD, KD_DATA.pack(milli))
        self.kd_request = KdRequest(seq, milli, now)
        self.events.append(('kd_pending', milli))

    def finish_kd(self, message=None):
        self.kd_request = None
        self.events.append(('kd_pending', None))
        if message:
            self.events.append(('message', message))

    def request_mode(self, mode, now):
        if mode == DAMPING and self.kd_request:
            raise ValueError('请等待板端确认整组阻尼 Kd')
        requested = self.mode_request.mode if self.mode_request else None
        if (not self.token or self.latched or now-self.fsm_rx > FSM_FRESH or
                now-self.health_rx > .5 or not mode_allowed(self.fsm, mode, requested)):
            raise ValueError('当前整机状态或遥测不允许此模式切换')
        takeover = mode == DAMPING and self.fsm['state'] == 'DEBUG_RESERVED'
        if mode != STANDBY and (self.pending or self.stopping or (self.targets and not takeover)):
            raise ValueError('请先等待逐台使能或失能确认，或请求零力矩待机')
        must_stop = self.owns or mode == STANDBY
        self.clear_controls()  # No old SET, ENABLE or KEEP may follow the new MODE.
        seq = self.send(MODE, bytes([mode]))
        self.mode_request = ModeRequest(mode, seq, now, must_stop)
        self.events.append(('mode_request', mode))
        self.events.append(('message', f'已请求{MODE_LABELS[mode]}，等待板端受理。'))

    def check_manual(self, now):
        if (self.damping or not manual_allowed(self.fsm, self.mode_request) or
                (self.fsm and now-self.fsm_rx > FSM_FRESH)):
            raise ValueError('整机模式不允许逐台调试，请检查板端模式和切换进度')

    def enable(self, motor_id, duration, now):
        self.check_manual(now)
        topology(motor_id)
        n = self.nodes.get(motor_id)
        if not self.token or self.latched or not enable_ready(n, now, self.fsm):
            raise ValueError('需无故障的 IDLE 成员和新鲜读数。转动中使能请先确认已进入调试模式')
        if motor_id in self.deadlines or motor_id in self.stopping:
            raise ValueError('该电机已有请求，须等待停机确认')
        duration = enable_seconds(duration)
        self.deadlines[motor_id] = now + duration
        self.send(ENABLE, bytes([motor_id]), motor_id, now)

    def enable_many(self, motor_ids, duration, now):
        """Queue one ENABLE per motor; return (queued, skipped).

        The firmware has no broadcast enable: every ID still passes the same
        mode / IDLE / fresh reading / lease checks as enable(). Motors that do
        not qualify are skipped and reported, not force-enabled.
        """
        queued, skipped = [], []
        for motor_id in motor_ids:
            try:
                self.enable(motor_id, duration, now)
                queued.append(motor_id)
            except (ValueError, TypeError) as exc:
                skipped.append((motor_id, str(exc)))
        return queued, skipped

    def apply(self, motor_id, values, now):
        self.check_manual(now)
        values = target(values)
        n = self.nodes.get(motor_id)
        if self.latched or motor_id not in self.targets or not fresh(n, now, active=True):
            raise ValueError('仅能对已确认 ACTIVE、反馈新鲜且由本窗口使能的电机应用目标')
        p, v, torque, kp, kd = (v/1000 for v in values)
        if abs(torque) + kp*abs(p-n['p']) + kd*abs(v-n['v']) > 1.95:
            raise ValueError('预计阻抗力矩过大；请降低误差 / Kp / Kd / 前馈，板端另有 2 Nm 保护')
        self.targets[motor_id] = values
        self.next_set = now
        self.events.append(('message', f'ID{motor_id} 已提交新目标；以表格中的板端目标回显为准。'))

    def disable(self, motor_id, now):
        self.check_manual(now)
        # A pending ENABLE may already be executing. Uncertain ownership -> stop all.
        if any(mid == motor_id for _, mid, _ in self.pending.values()):
            self.stop('使能 / 停机请求尚未确认时操作停止')
            return
        if motor_id not in self.targets:
            raise ValueError('该电机不由本窗口控制')
        del self.targets[motor_id]
        self.deadlines.pop(motor_id, None)
        self.stopping[motor_id] = now
        self.send(DISABLE, bytes([motor_id]), motor_id, now)

    def receive(self, frame, now):
        kind, stamp, token, data = frame
        if kind == INFO:
            if len(data) != INFO_DATA.size:
                raise ValueError('Robot14 INFO 长度不匹配')
            nonce, uid, clock, signature, lease, watchdog = INFO_DATA.unpack(data)
            if nonce != self.nonce:
                return
            if not token or (clock, signature, lease, watchdog) != (160000000, SIGNATURE, 100, 200):
                raise ValueError('固件版本 / 160MHz / 拓扑保护签名不匹配，请编译烧录本次 Robot14 固件')
            if self.token and token != self.token:
                raise ValueError('板端会话改变，可能复位；禁止恢复旧目标')
            self.token = token
            self.info = dict(uid=uid.hex(), clock=clock, signature=signature)
            self.events.append(('info', self.info))
        elif not self.token or token != self.token:
            return
        elif kind == DIAGNOSTIC:
            # Optional diagnostics never renew the feedback/control lease.
            if len(data) != DIAGNOSTIC_DATA.size or data[0] not in (1, 2):
                return
            event, reason, mid, phase, age, cmd_age, effort = DIAGNOSTIC_DATA.unpack(data)
            label, names = ('停机', STOP_REASONS) if event == 1 else ('SET 拒绝', SET_REASONS)
            cause = names[reason] if reason < len(names) else str(reason)
            state = PHASES[phase] if phase < len(PHASES) else '—'
            text = (f'{stamp} ms · {label} {cause} · ID{mid} {state} · '
                    f'反馈年龄 {age} ms / 指令年龄 {cmd_age} ms')
            if event == 2:
                text += f' · 估算力矩 {effort} mN·m'
            self.events.append(('diagnostic', text))
            return
        elif kind == ACTIVITY_REPORT:
            if len(data) != ACTIVITY_DATA.size:
                return
            idle, rx, tx, invalid, gaps, errors, peak, tec, rec, lec, flags = ACTIVITY_DATA.unpack(data)
            if ((peak > 1000 and peak != 0xffff) or rec > 127 or lec > 6 or
                    flags & ~(ACTIVITY_DMA_FAULT | ACTIVITY_CEL_SATURATED)):
                return
            self.events.append(('activity', dict(stamp=stamp, idle=idle, rx=rx, tx=tx,
                invalid=invalid, gaps=gaps, errors=errors, peak=None if peak == 0xffff else peak / 10,
                tec=tec, rec=rec, lec=lec, flags=flags)))
            return  # Independent diagnostics must not extend any lease.
        elif kind in (RATE_REPORT, DUAL_RATE_REPORT):
            members = ALL_MASK if kind == DUAL_RATE_REPORT else CAN2_MASK
            count = 2 if members == ALL_MASK else 1
            if (not self.fsm or self.fsm['members'] != members or len(data) != count * RATE_DATA.size):
                return
            reports = list(RATE_DATA.iter_unpack(data))
            # Recognize legacy readbacks too. Reject a malformed pair as a whole.
            if any(not 100 <= a[0] <= 500 or a[1] & ~CAN2_MASK for a in reports):
                return
            for bus, a in enumerate(reports, 2):
                self.events.append(('rate', dict(bus=bus, stamp=stamp, hz=a[0], waiting=a[1],
                    missed=a[2], deferred=a[3], gap_us=a[4], late_us=a[5],
                    sent=a[6:13], rx=a[13:])))
            return
        elif kind == KD_REPORT:
            if len(data) != KD_DATA.size:
                return
            milli, = KD_DATA.unpack(data)
            if milli > 800 or milli % 50:
                return
            self.kd_rx = now
            self.events.append(('kd', milli))
            req = self.kd_request
            if req and req.accepted and req.value == milli:
                self.finish_kd(f'板端已确认整组阻尼 Kd = {milli/1000:.2f}，复位后恢复 0.60。')
            return  # A preset report is not a motor feedback or control heartbeat.
        elif kind == NODE:
            n = decode_node(data, stamp, now)
            self.nodes[n['id']] = n
            if n['phase'] == 'IDLE':
                self.stopping.pop(n['id'], None)
            self.events.append(('node', n.copy()))
        elif kind == FSM:
            if len(data) != FSM_DATA.size:
                raise ValueError('Robot14 FSM 长度不匹配')
            state, destination, pending, fault, members, acks, flags = FSM_DATA.unpack(data)
            if state >= len(FSM_NAMES) or destination >= len(FSM_NAMES):
                raise ValueError('整机状态码无效')
            self.fsm_rx = now
            stopped = bool(flags & 1)
            self.fsm = dict(state=FSM_NAMES[state], target=FSM_NAMES[destination], pending=bool(pending),
                            fault=fault, members=members, acks=acks, stopped=stopped, rc_owns_modes=bool(flags & 2))
            self.events.append(('fsm', self.fsm))
            if destination == DAMPING:
                self.retire_controls()
            elif destination == STANDBY and flags & 2 and (pending or stopped):
                self.retire_controls(disarming=True)
            req = self.mode_request
            if state == 4 and not self.latched:
                if self.owns:
                    self.stop('板端整机故障锁存')
                else:
                    self.latched = True
            elif req and req.accepted and not pending and state == destination == req.mode and (state != STANDBY or stopped):
                self.mode_request = None
                self.events.append(('mode_request', None))
                self.events.append(('message', f'板端已确认{MODE_LABELS[state]}。'))
            elif self.damping and not req and destination != DAMPING:
                # Another control source left damping. Do not renew its new mode.
                self.damping = False
                self.events.append(('message', '板端已退出阻尼，本窗口停止续约。'))
        elif kind == STATE:
            if len(data) != STATE_DATA.size:
                raise ValueError('Robot14 STATE 长度不匹配')
            a = STATE_DATA.unpack(data)
            health = dict(stamp=a[0], latched=bool(a[1]), stop_pending=a[2], rejected=a[3],
                          overruns=a[4], bad_frames=a[5], bms_valid=a[6], power_valid=a[7],
                          bms_mv=a[8], power_mv=a[9], can=(a[10:15], a[15:20], a[20:25]))
            if health['latched']:
                self.latched = True
                if self.mode_request:
                    self.events.append(('mode_request', None))
                self.clear_controls()
            self.health_rx = now
            self.events.append(('state', health))
        elif kind == ACK:
            if len(data) != 3:
                raise ValueError('Robot14 ACK 长度不匹配')
            cmd, rejected, motor_id = data
            if cmd == SET_KD:
                if self.kd_request and stamp == self.kd_request.seq:
                    if rejected:
                        self.finish_kd('板端拒绝修改 Kd，请检查零力矩待机状态和全组反馈。')
                    else:
                        self.kd_request.accepted = True
                return
            if rejected == ACK_RETIRED and cmd in (ENABLE, SET, DISABLE, KEEP_DAMPING):
                self.retire_controls(disarming=cmd == KEEP_DAMPING)
                return
            if cmd in (MODE, KEEP_DAMPING):
                self.last_rx = now
                req = self.mode_request
                if cmd == KEEP_DAMPING:
                    if rejected and self.damping:
                        self.stop('板端拒绝阻尼续约')
                elif req and req.seq == stamp:  # Ignore superseded MODE replies.
                    if req.mode != motor_id:
                        raise ValueError('板端模式应答与请求不匹配')
                    if rejected:
                        if req.must_stop_on_rejection:
                            self.stop(f'板端拒绝{MODE_LABELS[req.mode]}')
                        else:
                            self.mode_request = None
                            self.events.append(('mode_request', None))
                            self.events.append(('message', f'板端拒绝{MODE_LABELS[req.mode]}，请检查成员状态。'))
                    else:
                        req.accepted = True
                        self.damping = req.mode == DAMPING
                        self.next_keep = now
                        self.events.append(('message', f'板端已受理{MODE_LABELS[req.mode]}，等待成员反馈。'))
                return
            req = self.pending.pop(stamp, None)
            if req and req[:2] != (cmd, motor_id):
                raise ValueError('Robot14 应答与请求不匹配')
            if rejected:
                if req:
                    self.deadlines.pop(motor_id, None)
                # An ENABLE reject might concern an already physically running motor.
                if cmd in (SET, DISABLE) or self.owns:
                    self.stop('板端拒绝请求，停止其余受控电机')
                self.events.append(('message', f'板端拒绝命令 {cmd} / ID{motor_id}，请检查反馈和状态。'))
            elif req and cmd == ENABLE and not self.latched:
                self.targets[motor_id] = ZERO
                self.events.append(('message', f'ID{motor_id} 使能请求已接收，零力矩握手中；等待 ACTIVE。'))
            elif req:
                self.events.append(('message', f'ID{motor_id} 停机请求已接收；等待 IDLE 实际确认。'))
        self.last_rx = now

    def step(self, now):
        if self.kd_request and now - self.kd_request.sent > .8:
            self.finish_kd('Kd 应答或回读超时，请核对板端设定值。')
        if self.token and now-self.last_rx > 1.0:
            raise OSError('板端遥测中断超过1秒，连接关闭；禁止自动恢复旧目标')
        if self.owns and now-self.ui_ms > .2:
            self.stop('界面心跳超时')
        if self.owns and now-self.last_rx > .5:
            self.stop('板端遥测超时')
        if self.owns and self.fsm and now-self.fsm_rx > FSM_FRESH:
            self.stop('整机状态遥测超时')
        if (self.mode_request or self.damping) and now-self.health_rx > .5:
            self.stop('整机健康遥测超时')
        req = self.mode_request
        if req and now-req.sent > (1.3 if req.accepted else .3):
            self.stop('整机模式切换确认超时' if req.accepted else '整机模式 ACK 超时')
        if any(now-sent > .3 for _, _, sent in self.pending.values()):
            self.stop('控制请求 ACK 超时')
        if any(now-sent > .65 for sent in self.stopping.values()):
            self.stop('选中电机停机未确认')
        for motor_id in list(self.targets):
            if now >= self.deadlines[motor_id]:
                self.disable(motor_id, now)
        if not self.token:
            if now-self.started > 3:
                raise ValueError('3秒内未收到匹配 Robot14 INFO；旧 ASCII / 单双机调参固件不能使用此窗口')
            if now >= self.next_hello:
                self.outbox.append(packet(HELLO, token=self.nonce))
                self.next_hello = now + .25
            return
        if now >= self.next_ping:
            self.send(PING)
            self.next_ping = now + .04
        if self.damping and now >= self.next_keep:
            self.send(KEEP_DAMPING)
            self.next_keep = now + .03
        if self.targets and not self.latched and now >= self.next_set:
            self.send(SET, batch(self.targets))
            self.next_set = now + .02


@dataclass(frozen=True)
class Action:
    name: str
    args: tuple = ()


class SessionLog(threading.Thread):
    """Optional disk writer. Serial I/O never waits for disk space or a flush."""
    def __init__(self, root, info, events):
        super().__init__(name='Robot14Log', daemon=True)
        self.folder = root / ('robot14-tuning-' + datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
        self.info, self.events = info, events
        self.items = queue.Queue(maxsize=512)
        self.finished = threading.Event()
        self.overflow = False

    def append(self, item):
        if not self.finished.is_set():
            try:
                self.items.put_nowait(item)
            except queue.Full:
                self.overflow = True
                self.finished.set()

    def run(self):
        try:
            self.folder.mkdir(parents=True)
            (self.folder/'session.json').write_text(json.dumps(self.info, indent=2), encoding='utf-8')
            with ((self.folder/'nodes.csv').open('w', newline='', encoding='utf-8-sig') as output,
                  (self.folder/'wire.bin').open('wb') as rawlog,
                  (self.folder/'commands.jsonl').open('w', encoding='utf-8') as commands):
                writer = csv.writer(output)
                writer.writerow(('host_monotonic', 'board_ms', 'id', 'bus', 'model', 'phase', 'flags',
                                 'p_rad', 'v_rad_s', 'torque_Nm', 'temp_C', 'fb_age_ms', 'p_age_ms',
                                 'v_age_ms', 'cmd_p_mrad', 'cmd_v_mrad_s', 'cmd_t_mNm', 'cmd_kp_milli',
                                 'cmd_kd_milli', 'fault_bits', 'fault_word', 'warning_word'))
                self.events.put(('recording', self.folder))
                while not self.finished.is_set() or not self.items.empty():
                    try:
                        now, data, wires, nodes = self.items.get(timeout=.05)
                    except queue.Empty:
                        continue
                    rawlog.write(data)
                    for wire in wires:
                        commands.write(json.dumps({'host_monotonic': now, 'type': wire[3],
                                                   'wire_hex': wire.hex()})+'\n')
                    for n in nodes:
                        writer.writerow((n['received'], n['stamp'], n['id'], n['bus'], n['model'],
                                         n['phase'], n['flags'], n['p'], n['v'], n['t'], n['temp'],
                                         n['fb_age'], n['p_age'], n['v_age'], *n['target'],
                                         n['faults'], n['fault_word'], n['warning_word']))
            if self.overflow:
                raise OSError('写盘积压，记录已中止，文件不完整')
        except Exception as exc:
            self.finished.set()
            self.events.put(('record_error', f'{exc} · {self.folder}'))
        else:
            self.events.put(('saved', self.folder))


class Worker:
    """One serial owner. UI never shares mutable model objects or calls serial."""
    def __init__(self, port, log_root, serial_factory=None):
        self.port = port
        self.log_root = Path(log_root)
        self.serial_factory = serial_factory
        self.actions = queue.Queue()
        self.events = queue.Queue()
        self.record_requests = queue.SimpleQueue()
        self.stop_event = threading.Event()
        self.close_event = threading.Event()
        self.ui_ms = time.monotonic()
        self.thread = threading.Thread(target=self.run, daemon=True, name='Robot14Serial')

    def start(self):
        self.thread.start()

    def submit(self, name, *args):
        if name == 'stop':
            self.stop_event.set()
        else:
            self.actions.put(Action(name, args))

    def set_recording(self, enabled):
        # Independent of motor commands: STOP may discard queued control actions.
        self.record_requests.put(enabled)

    def alive(self):
        self.ui_ms = time.monotonic()

    def close(self):
        self.close_event.set()

    def run(self):
        dev = None
        core = Controller(time.monotonic())
        confirmed = False
        closing = None
        needed_stop = False
        recorder = None
        try:
            if self.serial_factory:
                dev = self.serial_factory()
            else:
                sys.path.insert(0, str(Path(__file__).parent/'vendor'))
                import serial
                dev = serial.Serial(port=None, baudrate=115200, timeout=.005, write_timeout=.025)
                dev.dtr = False
                dev.rts = False
                dev.port = self.port
                dev.open()  # No explicit DTR/RTS pulse, reset or programmer call.
            parser = Parser()
            while True:
                now = time.monotonic()
                core.ui_ms = self.ui_ms
                if self.stop_event.is_set():
                    self.stop_event.clear()
                    while not self.actions.empty():
                        try: self.actions.get_nowait()
                        except queue.Empty: break
                    core.stop('操作者请求全部锁存停机')
                if self.close_event.is_set() and closing is None:
                    closing = now
                    needed_stop = core.owns or core.latched
                    if core.owns:
                        core.stop('关闭连接')
                # Bound work so incoming UI events cannot starve feedback/STOP.
                for _ in range(16):
                    if closing is not None or self.stop_event.is_set(): break
                    try: a = self.actions.get_nowait()
                    except queue.Empty: break
                    try:
                        if a.name == 'enable': core.enable(*a.args, now)
                        elif a.name == 'enable_all':
                            queued, skipped = core.enable_many(a.args[0], a.args[1], now)
                            if queued:
                                core.events.append(('message',
                                    '全部使能请求已入队：ID' + '、'.join(map(str, queued)) +
                                    f'（零力矩，{a.args[1]:g} 秒；以表格 ACTIVE 为准）'))
                            for mid, why in skipped:
                                core.events.append(('message', f'ID{mid} 未入队：{why}'))
                        elif a.name == 'apply': core.apply(*a.args, now)
                        elif a.name == 'kd': core.set_kd(*a.args, now)
                        elif a.name == 'mode': core.request_mode(*a.args, now)
                        elif a.name == 'disable': core.disable(*a.args, now)
                        elif a.name == 'select' and core.token: core.send(SELECT, bytes([a.args[0]]))
                    except (ValueError, TypeError) as exc:
                        core.events.append(('message', str(exc)))
                if not self.record_requests.empty() and closing is None:
                    if self.record_requests.get_nowait():
                        if core.info and (not recorder or recorder.finished.is_set()):
                            info = dict(core.info, port=self.port, host_nonce=core.nonce, protocol=1)
                            try:
                                writer = SessionLog(self.log_root, info, self.events)
                                writer.start()
                            except RuntimeError as exc:
                                self.events.put(('record_error', str(exc)))
                            else:
                                recorder = writer
                        else:
                            self.events.put(('record_error', '请先连接并等待握手确认'))
                    elif recorder:
                        recorder.finished.set()
                data = dev.read(2048)
                if data:
                    for frame in parser.feed(data, now): core.receive(frame, now)
                if closing is None:
                    core.step(now)
                for wire in core.outbox:
                    if dev.write(wire) != len(wire):
                        raise OSError('串口未完整写入；连接中止')
                if recorder and not recorder.finished.is_set() and (data or core.outbox):
                    nodes = [v for k, v in core.events if k == 'node']
                    recorder.append((now, data, tuple(core.outbox), nodes))
                core.outbox.clear()
                for kind, value in core.events:
                    self.events.put((kind, value))
                    if kind == 'state':
                        confirmed = value['latched'] and value['stop_pending'] == 0
                core.events.clear()
                if closing is not None and (not needed_stop or confirmed or now-closing > .7):
                    break
        except Exception as exc:
            # Best effort only; board leases/watchdog remain independent of host I/O.
            if dev is not None and core.owns:
                try: dev.write(packet(STOP))
                except Exception: pass
            self.events.put(('error', str(exc)))
        finally:
            if dev is not None:
                try: dev.close()
                except Exception: pass
            if recorder:
                recorder.finished.set()
                recorder.join()
            self.events.put(('closed', '全部停机已确认' if confirmed else
                             '连接已关闭；无本窗口受控电机' if not core.owns and not needed_stop and not core.latched else
                             '连接已关闭；物理停机未确认，请检查急停 / 供电，勿认为电机已停稳'))
