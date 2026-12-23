"""Robot14 v1 binary link. No Tk, reset, flash, or CAN access in this module.

Session tokens reject accidental stale/cross-firmware commands, NOT an auth layer.
The board remains the authoritative safety/phase owner. Host acceptance != motion.
"""
import csv
import robot14_faults as diag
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
STOP_DEBUG = 0x8F
STOP_REASONS = ('未知原因', '反馈超时', '控制指令超时', '估算力矩超限', '电机握手超时',
                '电机故障', '控制目标被拒绝', '通信故障', '收到停机请求', 'CAN 总线异常',
                '控制会话变化', '上位机控制超时', '状态机超时', '遥控信号丢失',
                '电机意外退出运行模式', '运行模式回读不匹配', '电机看门狗回读不匹配')
UART_ERRORS = {1: '串口数据滞留超过 50 ms', 2: '串口接收队列溢出', 4: '串口接收错误',
               8: '串口接收重启失败', 16: '串口发送失败', 32: '硬件接收溢出',
               64: '帧格式错误', 128: '检测到噪声'}


def stop_description(data):
    reason, source = data[1:3]
    label = STOP_REASONS[reason] if reason < len(STOP_REASONS) else '未知原因'
    if reason == 7:
        details = [text for bit, text in UART_ERRORS.items() if data[8] & bit]
        if details:
            label += ' · ' + '、'.join(details)
    elif source and reason in (1, 2, 3, 4, 5, 6, 9, 11, 14, 15, 16):
        label += f' · CAN{source}' if reason == 9 else f' · ID {source}'
    if reason == 5 and data[8]:
        label += ' · ' + diag.bits(data[8], diag.FEEDBACK)
    if reason == 6 and data[8]:
        label += ' · ' + diag.reject_text(data[8])
    return f'{label}（停机码 {reason}）'


SIGNATURE = 0x14A20C02
HEADER = struct.Struct('<2sBBHII')
INFO_DATA = struct.Struct('<I12sIIHH')
NODE_DATA = struct.Struct('<8Biiih5hHHIIH')
STATE_DATA = struct.Struct('<IBH7I15I')
FSM_DATA = struct.Struct('<4B2HB')
STANDBY, DAMPING, DEBUG = 1, 2, 3
FSM_NAMES = ('SELF_CHECK', 'ZERO_TORQUE', 'DAMPING', 'DEBUG_RESERVED', 'FAULT_LOCKED')
MODE_LABELS = {STANDBY: '零力矩待机', DAMPING: '整组阻尼', DEBUG: '逐台调试'}
FSM_FRESH = .5
LEG_GROUPS = {"Robot14-FSM3": (1, 2, 4), "Robot14-FSM4": (1, 2, 4, 5)}


def member_mask(ids):
    return sum(1 << (i - 1) for i in ids)


def check_leg_action(core, action, now, ids):
    mask = member_mask(ids)
    if not core.fsm or core.fsm['members'] != mask or now - core.fsm_rx > FSM_FRESH:
        raise ValueError(f'需要匹配的固件和新鲜状态反馈，成员掩码须为 0x{mask:04X}')
    if action.name == 'enable_all':
        if tuple(action.args[0]) != ids:
            raise ValueError('整组使能需要 ID ' + '、'.join(map(str, ids)))
        for mid in ids:
            node = core.nodes.get(mid)
            if (not fresh(node, now) or node['phase'] != 'IDLE' or not abs(node['v']) <= .1
                    or mid in core.deadlines or mid in core.stopping):
                raise ValueError(f'ID{mid} 尚未就绪，取消整组使能')
    elif action.name not in ('mode', 'kd') and action.args[0] not in ids:
        raise ValueError('仅允许操作单腿组内成员')

PHASES = ('IDLE', 'STOP_WAIT', 'MODE_WRITE', 'MODE_QUERY', 'MODE_WAIT',
          'WD_WRITE', 'WD_QUERY', 'WD_WAIT', 'ZERO', 'ENABLE', 'ENABLE_WAIT', 'ACTIVE', 'FAULT')
ZERO = (0, 0, 0, 0, 0)
CAPS = ((-12.57, 12.57), (-1, 1), (-1, 1), (0, 5), (0, 1))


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
    return not requested and not fsm['pending'] and fsm['state'] != FSM_NAMES[mode]


def manual_allowed(fsm, requested):
    return not requested and (fsm is None or (not fsm['pending'] and
                              fsm['state'] in ('ZERO_TORQUE', 'DEBUG_RESERVED')))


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
        self.stop_detail = self.host_stop = self.rejection = None
        self.stop_code = self.stop_source = self.kd = None
        self.health = {}
        self.fsm = self.mode_request = None
        self.fsm_rx = self.health_rx = float('-inf')
        self.damping = False
        self.next_keep = now
        self.kd_rx = float('-inf')
        self.kd_request = None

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
        self.targets.clear()
        self.pending.clear()
        self.deadlines.clear()
        self.stopping.clear()
        self.mode_request = None
        self.damping = False
        self.outbox.clear()

    def stop(self, reason):
        if not self.host_stop and not self.stop_detail:
            self.host_stop = reason
        self.clear_controls()
        self.latched = True
        self.send(STOP)
        self.events.append(('mode_request', None))
        self.events.append(('message', reason + '；已请求全部锁存停机，等待板端确认。'))

    def set_kd(self, milli, now):
        if type(milli) is not int or not 0 <= milli <= 800 or milli % 50:
            raise ValueError('Kd 范围为 0.00–0.80，步长 0.05')
        if (not self.token or self.latched or self.owns or self.kd_request or
                not self.fsm or self.fsm['members'] not in {member_mask(group) for group in LEG_GROUPS.values()} or
                self.fsm['state'] != 'ZERO_TORQUE' or self.fsm['pending'] or
                now - min(self.kd_rx, self.fsm_rx, self.health_rx) > FSM_FRESH):
            raise ValueError('请连接支持调节的单腿固件，在零力矩待机时设置 Kd')
        seq = self.send(SET_KD, struct.pack('<H', milli))
        self.kd_request = (seq, milli, now)

    def request_mode(self, mode, now):
        if mode == DAMPING and self.kd_request:
            raise ValueError('请等待板端确认 Kd')
        requested = self.mode_request.mode if self.mode_request else None
        if (not self.token or self.latched or now-self.fsm_rx > FSM_FRESH or
                now-self.health_rx > .5 or not mode_allowed(self.fsm, mode, requested)):
            raise ValueError('当前整机状态或遥测不允许此模式切换')
        if mode != STANDBY and (self.targets or self.pending or self.stopping):
            raise ValueError('逐台调试仍在进行，请先点击零力矩待机并等待整组失能确认')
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
        if not self.token or self.latched or not fresh(n, now) or n['phase'] != 'IDLE' or abs(n['v']) > .1:
            raise ValueError('必须连接匹配固件，电机处于 IDLE、有新鲜静止读数且未锁存停机')
        if motor_id in self.deadlines or motor_id in self.stopping:
            raise ValueError('该电机已有请求，须等待停机确认')
        duration = float(duration)
        if not math.isfinite(duration) or not 1 <= duration <= 60:
            raise ValueError('本次使能时长必须为 1–60 秒；到时自动请求该电机停机')
        self.deadlines[motor_id] = now + duration
        self.send(ENABLE, bytes([motor_id]), motor_id, now)

    def enable_many(self, motor_ids, duration, now):
        """Queue one ENABLE per motor; return (queued, skipped).

        The firmware has no broadcast enable: every ID still passes the same
        IDLE / fresh static reading / lease checks as enable(). Motors that do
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
        elif kind == STOP_DEBUG:
            if len(data) == 10 and data[0] == 1:
                self.stop_code, self.stop_source = data[1:3]
                detail = stop_description(data)
                if detail != self.stop_detail:
                    self.stop_detail = detail
                    self.events.append(('message', detail))
            elif len(data) == 10 and data[0] == 2:
                src = f' ID {data[2]}' if data[1] > 3 and data[2] else ''
                self.rejection = '目标被拒绝' + src + ' · ' + diag.reject_text(data[1])
                self.events.append(('message', self.rejection))
        elif kind == KD_REPORT:
            if len(data) != 2:
                return
            milli, = struct.unpack('<H', data)
            if milli > 800 or milli % 50:
                return
            self.kd = milli
            self.kd_rx = now
            self.events.append(('kd', milli))
            if self.kd_request and milli == self.kd_request[1]:
                self.kd_request = None
                self.events.append(('message', f'板端已确认整组 Kd = {milli/1000:.2f}，复位后恢复 0.60。'))
        elif kind == NODE:
            n = decode_node(data, stamp, now)
            self.nodes[n['id']] = n
            if n['phase'] == 'IDLE':
                self.stopping.pop(n['id'], None)
            self.events.append(('node', n.copy()))
        elif kind == FSM:
            if len(data) != FSM_DATA.size:
                raise ValueError('Robot14 FSM 长度不匹配')
            state, destination, pending, fault, members, acks, stopped = FSM_DATA.unpack(data)
            if state >= len(FSM_NAMES) or destination >= len(FSM_NAMES):
                raise ValueError('整机状态码无效')
            self.fsm_rx = now
            self.fsm = dict(state=FSM_NAMES[state], target=FSM_NAMES[destination], pending=bool(pending),
                            fault=fault, members=members, acks=acks, stopped=bool(stopped))
            self.events.append(('fsm', self.fsm))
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
            if health['latched'] and self.stop_detail:
                health['stop_detail'] = self.stop_detail
            if health['latched']:
                self.latched = True
                if self.mode_request:
                    self.events.append(('mode_request', None))
                self.clear_controls()
            self.health = health
            self.health_rx = now
            self.events.append(('state', health))
        elif kind == ACK:
            if len(data) != 3:
                raise ValueError('Robot14 ACK 长度不匹配')
            cmd, rejected, motor_id = data
            if cmd == SET_KD:
                if rejected and self.kd_request and stamp == self.kd_request[0]:
                    self.kd_request = None
                    self.events.append(('message', '板端拒绝 Kd，请先回到零力矩待机并等待全部电机静止。'))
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
        if self.kd_request and now - self.kd_request[2] > .8:
            self.kd_request = None
            self.events.append(('message', 'Kd 回读超时，请核对板端设定值。'))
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


def tx_summary(wire):
    kind = wire[3]
    data = wire[14:-2]
    command = dict(op={ENABLE:'使能', SET:'目标', STOP:'锁存停机', DISABLE:'失能',
                       MODE:'切换模式', SET_KD:'整组 Kd'}[kind],
                   sequence=HEADER.unpack_from(wire)[4], time_ns=time.time_ns())
    if kind in (ENABLE, DISABLE):
        command['id'] = data[0]
    elif kind == MODE:
        command['mode'] = MODE_LABELS.get(data[0])
    elif kind == SET_KD:
        command['kd'] = struct.unpack('<H',data)[0]/1000
    elif kind == SET:
        mask = struct.unpack_from('<H',data)[0]
        ids = [i+1 for i in range(14) if mask & (1 << i)]
        command['targets'] = {mid:[v/1000 for v in struct.unpack_from('<5h',data,2+10*j)]
                              for j,mid in enumerate(ids)}
    return command


class Worker:
    """One serial owner. UI never shares mutable model objects or calls serial."""
    def __init__(self, port, log_root, serial_factory=None, *, leg_ids=None):
        self.leg_ids = leg_ids
        self.relay = None
        self.port = port
        self.log_root = Path(log_root)
        self.serial_factory = serial_factory
        self.actions = queue.Queue()
        self.events = queue.Queue()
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
        journal = diag.Journal(None)
        expected = member_mask(self.leg_ids) if self.leg_ids else 0
        try:
            folder = self.log_root / ('robot14-tuning-' + datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
            folder.mkdir(parents=True)
            self.events.put(('folder', str(folder)))
            journal = diag.Journal(folder)
            if self.serial_factory:
                dev = self.serial_factory()
            else:
                sys.path.insert(0, str(Path(__file__).parent/'vendor'))
                import serial
                dev = serial.Serial(port=None, baudrate=115200, timeout=.005, write_timeout=.025)
                dev.dtr = False
                dev.rts = False
                if sys.platform.startswith("linux"):
                    dev.exclusive = True
                dev.port = self.port
                dev.open()  # No explicit DTR/RTS pulse, reset or programmer call.
            if self.leg_ids == LEG_GROUPS['Robot14-FSM4'] and sys.platform.startswith('linux'):
                try:
                    from ros_fsm3.relay import Relay
                    self.relay = Relay(folder, self.events)
                except Exception as exc:
                    self.events.put(('ros', 'ROS 2 共享未启动 · '+str(exc)))
            parser = Parser()
            with (folder/'nodes.csv').open('w', newline='', encoding='utf-8-sig') as output:
                writer = csv.writer(output)
                writer.writerow(('host_monotonic', 'board_ms', 'id', 'bus', 'model', 'phase', 'flags',
                                 'p_rad', 'v_rad_s', 'torque_Nm', 'temp_C', 'fb_age_ms', 'p_age_ms',
                                 'v_age_ms', 'cmd_p_mrad', 'cmd_v_mrad_s', 'cmd_t_mNm', 'cmd_kp_milli',
                                 'cmd_kd_milli', 'fault_bits', 'fault_word', 'warning_word'))
                with (folder/'wire.bin').open('wb') as rawlog, (folder/'commands.jsonl').open('w', encoding='utf-8') as commands:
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
                                if self.leg_ids:
                                    check_leg_action(core, a, now, self.leg_ids)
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
                        data = dev.read(2048)
                        if data:
                            rawlog.write(data)
                            for frame in parser.feed(data, now): core.receive(frame, now)
                        if closing is None:
                            core.step(now)
                        local = []
                        for wire in core.outbox:
                            commands.write(json.dumps({'host_monotonic':now, 'type':wire[3], 'wire_hex':wire.hex()})+'\n')
                            if dev.write(wire) != len(wire):
                                raise OSError('串口未完整写入；连接中止')
                            if self.relay and wire[3] in (ENABLE, SET, STOP, DISABLE, MODE, SET_KD):
                                local.append(tx_summary(wire))
                        core.outbox.clear()
                        fault = diag.describe(core, expected)
                        change = journal.change(fault)
                        if change:
                            self.events.put(('fault', change))
                            if journal.error:
                                self.events.put(('ros','故障记录写入失败 · '+journal.error))
                        if self.relay and core.token:
                            self.relay.push(core, parser.bad, now, fault, change, local)
                        for kind, value in core.events:
                            self.events.put((kind, value))
                            if kind == 'info':
                                (folder/'session.json').write_text(json.dumps(dict(value, port=self.port, host_nonce=core.nonce, protocol=1), indent=2), encoding='utf-8')
                            if kind == 'node':
                                n = value
                                writer.writerow((n['received'], n['stamp'], n['id'], n['bus'], n['model'],
                                                 n['phase'], n['flags'], n['p'], n['v'], n['t'], n['temp'],
                                                 n['fb_age'], n['p_age'], n['v_age'], *n['target'],
                                                 n['faults'], n['fault_word'], n['warning_word']))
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
            fault = dict(summary='串口或协议异常 · '+str(exc), error=type(exc).__name__)
            change = journal.change(fault)
            if change:
                self.events.put(('fault', change))
            if self.relay:
                self.relay.push(core, parser.bad, time.monotonic(), fault, change, [], str(exc))
            self.events.put(('error', str(exc)))
        finally:
            if dev is not None:
                try: dev.close()
                except Exception: pass
            if self.relay:
                self.relay.close()
            self.events.put(('closed', '全部停机已确认' if confirmed else
                             '连接已关闭；无本窗口受控电机' if not core.owns and not needed_stop and not core.latched else
                             '连接已关闭；物理停机未确认，请检查急停 / 供电，勿认为电机已停稳'))
