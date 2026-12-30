"""Robot14 v1 binary link. No Tk, reset, flash, or CAN access in this module.

Session tokens reject accidental stale/cross-firmware commands, NOT an auth layer.
The board remains the authoritative safety/phase owner. Host acceptance != motion.
"""
import binascii
import csv
import robot14_faults as diag
import robot14_guards as guards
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
DRIVE_SET = 11
DRIVES = {0:'MIT', 2:'速度', 5:'CSP 位置'}
STOP_DEBUG = 0x8F
STOP_REASONS = ('未知原因', '反馈超时', '控制指令超时', '估算力矩超限', '电机握手超时',
                '电机故障', '控制目标被拒绝', '通信故障', '收到停机请求', 'CAN 总线异常',
                '控制会话变化', '上位机控制超时', '状态机超时', '遥控信号丢失',
                '电机意外退出运行模式', '运行模式回读不匹配', '电机看门狗回读不匹配', '反馈力矩超限', '原生参数回读失败', '原生模式行程或速度超限')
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
    elif source and reason in (1, 2, 3, 4, 5, 6, 9, 11, 14, 15, 16, 17, 18, 19):
        label += f' · CAN{source}' if reason == 9 else f' · ID {source}'
    if reason == 5 and data[8]:
        label += ' · ' + diag.bits(data[8], diag.FEEDBACK)
    if reason == 6 and data[8]:
        label += ' · ' + diag.reject_text(data[8])
    return f'{label}（停机码 {reason}）'


LEGACY_SIGNATURE = 0x14A20C03
C04_SIGNATURE = 0x14A20C04
C05_SIGNATURE = 0x14A20C05
C06_SIGNATURE = 0x14A20C06
C07_SIGNATURE = 0x14A20C07
SIGNATURE = 0x14A20C08
DIRECT_SIGNATURES = (SIGNATURE, C07_SIGNATURE, C06_SIGNATURE, C05_SIGNATURE)
SUPPORTED_SIGNATURES = (*DIRECT_SIGNATURES, C04_SIGNATURE, LEGACY_SIGNATURE)
HEADER = struct.Struct('<2sBBHII')
INFO_DATA = struct.Struct('<I12sIIHH')
NODES = 0x97
HELLO_GROUPED = 0x47525031
NODE_DATA = struct.Struct('<8Biiih5hHHIIH')
STATE_DATA = struct.Struct('<IBH7I15I')
FSM_DATA = struct.Struct('<4B2HB')
DIAGNOSTIC = 0x8F
ACK_RETIRED = 2  # Board has already replaced debug outputs with damping.
DIAGNOSTIC_DATA = struct.Struct('<4BHHh')
# motor_network.h: MOTOR_STOP_* and robot_link.c: SET_REASON_* are distinct.
DIAG_STOP_NAMES = ('UNKNOWN', 'FEEDBACK_AGE', 'COMMAND_AGE', 'EFFORT', 'HANDSHAKE',
                'MOTOR_FAULT', 'SET_REJECT', 'TRANSPORT', 'REQUEST', 'CAN_FATAL',
                'NEW_SESSION', 'HOST_LEASE', 'FSM_TIMEOUT', 'RC_SIGNAL')
SET_REASONS = ('OK', 'SIZE', 'MASK', 'LATCHED', 'COMMAND', 'PHASE', 'HANDSHAKE',
               'NOT_SEEN', 'AGE', 'EFFORT', 'APPLY') + diag.REJECT[11:]
STANDBY, DAMPING, DEBUG = 1, 2, 3
FSM_NAMES = ('SELF_CHECK', 'ZERO_TORQUE', 'DAMPING', 'DEBUG_RESERVED', 'FAULT_LOCKED')
MODE_LABELS = {STANDBY: '零力矩待机', DAMPING: '整组阻尼', DEBUG: '逐台调试'}
FSM_FRESH = .5
ALL_IDS = tuple(range(1, 15))
CAN2_MASK = 0x007f
CAN3_MASK = 0x3f80
ROS_REAL = '/pico/robot14'
ROS_SIM = '/pico/robot14/sim'


def group_ids(mask=0x3fff):
    if type(mask) is not int or not 0 < mask <= 0x3fff:
        raise ValueError("清单为空或包含范围外的 ID")
    return tuple(i for i in ALL_IDS if mask & (1 << (i-1)))


def checked_ids(ids):
    if (not isinstance(ids, (tuple, list)) or not ids or
            any(type(i) is not int or i not in ALL_IDS for i in ids) or len(set(ids)) != len(ids)):
        raise ValueError("清单应包含 1–14 之间的电机 ID，不能为空或重复")
    return tuple(sorted(ids))


def bus_fault(can, ids):
    return next((bus for bus in sorted({topology(i)[0] for i in ids}) if can[bus-1][2]), None)



def member_mask(ids):
    return sum(1 << (i - 1) for i in ids)


def check_leg_action(core, action, now, ids, *, ready_subset=False):
    mask = member_mask(ids)
    if not core.fsm or core.fsm['members'] != mask or now - core.fsm_rx > FSM_FRESH:
        raise ValueError(f'需要匹配的固件和新鲜状态反馈，成员掩码须为 0x{mask:04X}')
    if action.name == 'enable_all':
        requested = tuple(action.args[0])
        if not requested or requested != tuple(i for i in ids if i in requested) or (not ready_subset and requested != ids):
            raise ValueError('整组使能需要 ID ' + '、'.join(map(str, ids)))
        for mid in requested:
            node = core.nodes.get(mid)
            if (not enable_ready(node, now, core.fsm)
                    or mid in core.deadlines or mid in core.stopping):
                raise ValueError(f'ID{mid} 尚未就绪，取消整组使能')
    elif action.name not in ('mode', 'kd') and action.args[0] not in ids:
        raise ValueError('仅允许操作清单内成员')

PHASES = ('IDLE', 'STOP_WAIT', 'MODE_WRITE', 'MODE_QUERY', 'MODE_WAIT',
          'WD_WRITE', 'WD_QUERY', 'WD_WAIT', 'ZERO', 'ENABLE', 'ENABLE_WAIT', 'ACTIVE', 'FAULT')
ZERO = (0, 0, 0, 0, 0)
CAPS = ((-12.57, 12.57), (-1, 1), (-5, 5), (0, 5), (0, 1))


def topology(motor_id):
    if not 1 <= motor_id <= 14:
        raise ValueError('电机 ID 必须为 1–14')
    return (2 if motor_id <= 7 else 3), ('RS00' if motor_id in (1, 2, 3, 8, 9, 10) else 'RS10P')


# RS00 261009 and RS10P 261016, pp. 6–7. CAN full-scale is unchanged.
RATINGS_NM = {'RS00': (5.0, 100, None), 'RS10P': (14.0, 50, 9.5)}
RATED_PHASE_APK = {'RS00': 4.7, 'RS10P': 5.3}
TORQUE_LIMITS = {model: spec[0] for model, spec in RATINGS_NM.items()}


def torque_limit(mid, signature=SIGNATURE):
    model = topology(mid)[1]
    if signature not in (SIGNATURE,C07_SIGNATURE) and model == 'RS10P':
        return 9.5
    return TORQUE_LIMITS[model]


def native_current_limit(mid, drive, signature=SIGNATURE):
    if drive not in (2, 5):
        raise ValueError('电流寄存器只适用于速度和 CSP 模式')
    model = topology(mid)[1]
    if signature not in (SIGNATURE,C07_SIGNATURE):
        return .55 if mid == 7 and drive == 5 else .50
    return RATED_PHASE_APK[model]


def speed_summary(mid, p):
    return (f"ID {mid} MCU 已回读 · MIT {p['mit_speed']:g} · CSP {p['csp_speed']:g} · "
            f"速度模式 {p['velocity']:g} rad/s · 加速度 {p['accel']:g} rad/s² · "
            f"反馈保护 MIT {p['speed']:g} / 原生 {p['native_speed']:g} rad/s")


def torque_info(mid, ros=False, signature=SIGNATURE, *, limit=None):
    model = topology(mid)[1]
    rated, rpm, stall = RATINGS_NM[model]
    extra = f' · 堵转额定 {stall:g} Nm' if stall else ''
    cap = torque_limit(mid, signature)
    limit = cap if limit is None else min(cap, limit)
    return (f'ID {mid}  {model} · C{signature & 255:02d}  |  力矩上限 {limit:g} Nm'
            f'  |  旋转额定 {rated:g} Nm @ {rpm} rpm{extra}')


def torque_preview(mid, torque, signature=SIGNATURE, *, limit=None):
    """Offline comparison only. Never creates a packet or changes control state."""
    if not math.isfinite(torque):
        raise ValueError('请输入有限数值')
    rated, _, stall = RATINGS_NM[topology(mid)[1]]
    cap = torque_limit(mid, signature)
    limit = cap if limit is None else min(cap, limit)
    amount = abs(torque)
    return dict(rated=rated, stall=stall, exceeds_rating=amount>rated,
                exceeds_stall=None if stall is None else amount>stall,
                exceeds_desktop=amount>limit, exceeds_ros=amount>limit)

def ros_target(values, position, mid, signature=SIGNATURE, speed=.2):
    p,v,t,kp,kd = target(values, mid, signature, speed=speed)
    if kp and abs(p/1000-position) > .10:
        raise ValueError('ROS 2 位置差上限 0.1 rad')
    return p,v,t,kp,kd


def crc(data):
    return binascii.crc_hqx(data, 0xffff)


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
            payload = bytes(self.buffer[14:total - 2])
            if kind == NODES:
                size = NODE_DATA.size
                if len(payload) != 3 * size:
                    self.bad += 1
                else:
                    frames.extend((NODE, seq, token, payload[i:i+size]) for i in range(0, len(payload), size))
            else:
                frames.append((kind, seq, token, payload))
            del self.buffer[:total]
            self.started = now
        return frames


def target(values, mid, signature=SIGNATURE, *, speed=1.):
    limit = torque_limit(mid, signature)
    if len(values) != 5:
        raise ValueError('需要 p / v / τ / Kp / Kd 五项')
    floats = tuple(float(v) for v in values)
    if any(not math.isfinite(v) or not lo <= v <= hi for v, (lo, hi) in zip(floats, CAPS[:1] + ((-speed,speed),(-limit, limit)) + CAPS[3:])):
        raise ValueError(f'超出整机调试限幅：p ±12.57 rad，v ±{speed:g} rad/s，τ ±{limit:g} Nm，Kp 0–5，Kd 0–1')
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
                drive=a[7]&127, native=bool(a[7]&128), mode=mode, faults=faults, p=a[8]/1000, v=a[9]/1000, t=a[10]/1000,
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


def enable_ready(node, now, fsm):
    """Use the same admission rule for single, group and queued ENABLE."""
    if (not fresh(node, now) or node['phase'] != 'IDLE' or node['faults'] or
            node['fault_word'] or not math.isfinite(node['v'])):
        return False
    if fsm:
        if fsm['pending'] or not (fsm['members'] & (1 << (node['id'] - 1))):
            return False
        if fsm['state'] == 'DEBUG_RESERVED':
            return True
        if fsm['state'] != 'ZERO_TORQUE' or fsm.get('rc_owns_modes'):
            return False
    return abs(node['v']) <= .1


@dataclass
class ModeRequest:
    mode: int
    seq: int
    sent: float
    must_stop_on_rejection: bool
    accepted: bool = False


class Controller:
    """Deterministic serial-owner state machine; caller must use only one thread."""
    def __init__(self, now, nonce=None, *, grouped=False):
        self.hello_seq = HELLO_GROUPED if grouped else 0
        self.nonce = nonce or secrets.randbits(32) or 1
        self.token = 0
        self.seq = 0
        self.started = self.last_rx = self.ui_ms = now
        self.next_hello = self.next_ping = self.next_set = now
        self.nodes = {}
        self.csp_diag = None
        self.native = {}
        self.targets = {}
        self.watches = {}
        self.profiles = {}
        for mid in range(1, 15):
            try:
                self.profiles[mid] = guards.load(mid, torque_limit(mid))
            except (ValueError, OSError, OverflowError, RecursionError):
                self.profiles[mid] = None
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
        self.watches.clear()
        self.native.clear()
        self.targets.clear()
        self.pending.clear()
        self.deadlines.clear()
        self.stopping.clear()
        self.mode_request = None
        self.damping = False
        self.outbox.clear()

    def retire_debug(self):
        # An external handover is not a fault. Do not start renewing the
        # other source's damping, or discard a queued STOP / standby request.
        if self.latched or self.mode_request or self.damping:
            return
        if self.targets or self.pending or self.stopping:
            self.clear_controls()
            self.events.append(('message', '板端阻尼已接管，已撤销逐台目标；本窗口不续约。'))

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
                not self.fsm or not 0 < self.fsm['members'] <= 0x3fff or
                self.fsm['state'] != 'ZERO_TORQUE' or self.fsm['pending'] or
                now - min(self.kd_rx, self.fsm_rx, self.health_rx) > FSM_FRESH):
            raise ValueError('请连接支持调节的电机组固件，在零力矩待机时设置 Kd')
        seq = self.send(SET_KD, struct.pack('<H', milli))
        self.kd_request = (seq, milli, now)

    def request_mode(self, mode, now):
        if mode == DAMPING and self.kd_request:
            raise ValueError('请等待板端确认 Kd')
        requested = self.mode_request.mode if self.mode_request else None
        if (not self.token or self.latched or now-self.fsm_rx > FSM_FRESH or
                now-self.health_rx > .5 or not mode_allowed(self.fsm, mode, requested)):
            raise ValueError('当前整机状态或遥测不允许此模式切换')
        if mode == DAMPING and self.native:
            raise ValueError('速度或 CSP 请先返回零力矩待机，再切换阻尼')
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

    def enable(self, motor_id, duration, now, drive=0):
        self.check_manual(now)
        topology(motor_id)
        n = self.nodes.get(motor_id)
        if not self.token or self.latched or not enable_ready(n, now, self.fsm) or (drive and abs(n['v']) > .1):
            raise ValueError('需要无故障的 IDLE 和新鲜反馈，只有已确认的调试模式允许 MIT 转动中使能')
        if self.native or (drive and self.owns):
            raise ValueError('速度和 CSP 仅限单台，请先停止并等待 IDLE')
        if drive and self.fsm and self.fsm.get('rc_owns_modes'):
            raise ValueError('遥控器已接管，无法使能速度或 CSP')
        if drive and (drive not in (2,5) or not n.get('native') or not self.fsm or
                      not self.fsm['members'] & (1 << (motor_id-1))):
            raise ValueError('请烧录支持速度和 CSP 的电机组固件')
        if motor_id in self.deadlines or motor_id in self.stopping:
            raise ValueError('该电机已有请求，须等待停机确认')
        duration = float(duration)
        if not math.isfinite(duration) or not 1 <= duration <= 60:
            raise ValueError('本次使能时长必须为 1–60 秒；到时自动请求该电机停机')
        profile = self.profiles[motor_id]
        if profile is None:
            raise ValueError(f'ID {motor_id} 保护配置无效，请重新保存并重连')
        if not self.info or self.info['signature'] not in DIRECT_SIGNATURES:
            profile = dict(profile, mit_error=min(.1, profile['mit_error']),
                           csp_error=min(.1, profile['csp_error']))
        if drive == 2:
            profile = dict(profile, travel=min(.5, profile['travel']))
        self.watches[motor_id] = guards.Watch(profile, n['p'], native=bool(drive))
        self.deadlines[motor_id] = now + duration
        if drive:
            self.csp_diag = None
            self.native[motor_id] = (drive, 0)
        data = bytes([motor_id,drive] if drive else [motor_id])
        if self.info and self.info['signature'] == SIGNATURE:
            data = bytes([motor_id,drive]) + guards.speed_payload(profile)
        self.send(ENABLE, data, motor_id, now)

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

    def csp_range(self):
        return 1.0 if self.info and self.info['signature'] in (*DIRECT_SIGNATURES, C04_SIGNATURE) else .5

    def manual_target(self, mid, drive, value, now):
        self.check_manual(now)
        n = self.nodes.get(mid)
        if (self.latched or mid not in self.targets or not fresh(n, now, True)
                or n['drive'] != drive or n['faults'] or n['fault_word']):
            raise ValueError('需要匹配模式、无故障且反馈新鲜的 ACTIVE 电机')
        if drive:
            return self.apply_drive(mid, drive, value, now)
        return self.apply(mid, value, now)

    def apply_drive(self, motor_id, drive, value, now):
        self.check_manual(now)
        n = self.nodes.get(motor_id)
        if (self.latched or motor_id not in self.targets or not fresh(n, now, True)
                or drive not in (2,5) or n.get('drive') != drive
                or self.native.get(motor_id, (None,))[0] != drive):
            raise ValueError('需先按所选模式使能并等待板端 ACTIVE')
        watch = self.watches[motor_id]
        lim = watch.limits['velocity'] if drive == 2 else min(self.csp_range(),watch.limits['travel'])
        if not math.isfinite(value) or abs(value) > lim:
            raise ValueError(f'目标须在 ±{lim:g} 内')
        milli = round(value*1000)
        # CSP wire value is relative. Host guard monitors absolute error only,
        # without assigning fictitious MIT gains to the drive's position loop.
        if drive == 5:
            goal = round(watch.origin*1000)+milli
            if abs(goal/1000-n['p']) > watch.limits['csp_error']+1e-9:
                raise ValueError(f"CSP 位置差超过当前跟踪上限 {watch.limits['csp_error']:g} rad，请核对固件版本和运动保护")
            self.targets[motor_id] = (goal,0,0,0,0)
        else:
            self.targets[motor_id] = (0,milli,0,0,0)
        self.native[motor_id] = (drive,milli)
        self.next_set = now
        self.events.append(('message',f'ID{motor_id} {DRIVES[drive]} 已提交 {milli/1000:g}，请核对板端回读'))

    def checked_target(self, motor_id, values, now):
        if self.native:
            raise ValueError('原生模式不能发送 MIT 目标')
        self.check_manual(now)
        if not self.info:
            raise ValueError('尚未完成固件握手')
        signature = self.info['signature']
        values = target(values, motor_id, signature, speed=self.profiles[motor_id]['mit_speed'])
        n = self.nodes.get(motor_id)
        if self.latched or motor_id not in self.targets or not fresh(n, now, active=True):
            raise ValueError('仅能对已确认 ACTIVE、反馈新鲜且由本窗口使能的电机应用目标')
        p, v, torque, kp, kd = (v/1000 for v in values)
        limit = torque_limit(motor_id, signature)
        if not (abs(torque) + kp*abs(p-n['p']) + kd*abs(v-n['v']) <= limit):
            raise ValueError(f'估算力矩超过 {limit:g} Nm，请降低误差、增益或前馈')
        self.watches[motor_id].check_command(values, n)
        return values

    def apply(self, motor_id, values, now):
        self.targets[motor_id] = self.checked_target(motor_id, values, now)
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
        self.native.pop(motor_id, None)
        del self.targets[motor_id]
        self.watches.pop(motor_id, None)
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
            if not token or signature not in SUPPORTED_SIGNATURES or (clock, lease, watchdog) != (160000000, 100, 200):
                raise ValueError('固件版本 / 160MHz / 拓扑保护签名不匹配，请编译烧录本次 Robot14 固件')
            if self.token and token != self.token:
                raise ValueError('板端会话改变，可能复位；禁止恢复旧目标')
            if self.info and self.info['signature'] != signature:
                raise ValueError('连接期间固件版本改变，请重新连接')
            if not self.info and signature != SIGNATURE:
                # Never increase a user-defined limit or overwrite the saved file.
                for mid, profile in self.profiles.items():
                    if profile is not None:
                        profile['torque'] = min(profile['torque'], torque_limit(mid, signature))
                        profile.update(mit_speed=min(1.,profile['mit_speed']),csp_speed=.2,
                                       velocity=min(.3,profile['velocity']),accel=.5,
                                       native_speed=min(.5,profile['native_speed']))
                self.events.append(('message','旧固件不支持速度参数下发。CSP 限速 0.20 rad/s，加速度 0.5 rad/s²。'))
            self.token = token
            self.info = dict(uid=uid.hex(), clock=clock, signature=signature)
            self.events.append(('info', dict(self.info, profiles=self.profiles)))
        elif not self.token or token != self.token:
            return
        elif kind == DIAGNOSTIC:
            # Optional diagnostics never renew the feedback/control lease.
            if len(data) != DIAGNOSTIC_DATA.size or data[0] not in (1, 2):
                return
            event, reason, mid, phase, age, cmd_age, effort = DIAGNOSTIC_DATA.unpack(data)
            label, names = ('停机', DIAG_STOP_NAMES) if event == 1 else ('SET 拒绝', SET_REASONS)
            cause = names[reason] if reason < len(names) else str(reason)
            state = PHASES[phase] if phase < len(PHASES) else '—'
            text = (f'{stamp} ms · {label} {cause} · ID{mid} {state} · '
                    f'反馈年龄 {age} ms / 指令年龄 {cmd_age} ms')
            if event == 1:
                detail = stop_description(data)
                if detail == self.stop_detail:
                    return
                self.stop_code, self.stop_source = reason, mid
                self.stop_detail = detail
                text += ' · ' + detail
            else:
                src = f' ID {mid}' if reason > 3 and mid else ''
                self.rejection = '目标被拒绝' + src + ' · ' + diag.reject_text(reason)
                text += f' · {self.rejection}'
                text += f' · 原生目标 {effort}（毫单位）' if reason >= 11 else f' · 估算力矩 {effort} mN·m'
            self.events.append(('diagnostic', text))
            return
        elif kind == 0x96 and len(data)==23:
            mid,age,limit,iq,kp,vp,vi = struct.unpack('<BH5f',data)
            if mid in (7,14) and all(math.isfinite(x) for x in (limit,iq,kp,vp,vi)):
                if self.csp_diag is None:
                    self.events.append(('message',f'ID{mid} CSP 回读限流 {limit:.2f} A · 位置 Kp {kp:g} · 速度 Kp {vp:g} / Ki {vi:g}'))
                self.csp_diag = (now,age,limit,iq,kp,vp,vi)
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
            mid = n['id']
            if mid in self.targets and fresh(n, now, active=True):
                drive = self.native.get(mid,(0,))[0]
                watch = self.watches[mid]
                reason = watch.observe(self.targets[mid], n, now, csp=drive==5)
                if n['drive'] != drive:
                    reason = '运行模式与请求不符' 
                if reason:
                    self.stop(f'ID {mid} 上位机运动保护 · {reason}')
                else:
                    tracking = watch.tracker.update(now, n, self.targets[mid])
                    if tracking:
                        n['position_tracking'] = tracking
            elif mid in self.watches:
                self.watches[mid].tracker.key = None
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
                self.retire_debug()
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
            if len(data) != 3 and not (len(data)==15 and data[0]==ENABLE):
                raise ValueError('Robot14 ACK 长度不匹配')
            cmd, rejected, motor_id = data[:3]
            if cmd == SET_KD:
                if rejected and self.kd_request and stamp == self.kd_request[0]:
                    self.kd_request = None
                    self.events.append(('message', '板端拒绝 Kd，请先回到零力矩待机并等待全部电机静止。'))
                return
            if rejected == ACK_RETIRED and cmd in (ENABLE, SET, DISABLE, DRIVE_SET):
                self.retire_debug()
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
                    self.native.pop(motor_id,None)
                    self.watches.pop(motor_id, None)
                # An ENABLE reject might concern an already physically running motor.
                if cmd in (SET, DRIVE_SET, DISABLE) or self.owns:
                    self.stop('板端拒绝请求，停止其余受控电机')
                self.events.append(('message', f'板端拒绝命令 {cmd} / ID{motor_id}，请检查反馈和状态。'))
            elif req and cmd == ENABLE and not self.latched:
                if self.info['signature'] == SIGNATURE:
                    if data[3:] != guards.speed_payload(self.watches[motor_id].limits):
                        self.stop(f'ID {motor_id} MCU 速度参数回读缺失或不匹配')
                        return
                    readback = dict(zip(guards.SPEED_KEYS, (v/1000 for v in struct.unpack('<6H',data[3:]))))
                    self.events.append(('speed_readback',(motor_id,readback)))
                    self.events.append(('message',speed_summary(motor_id,readback)))
                drive = self.native.get(motor_id,(0,))[0]
                self.targets[motor_id] = ((round(self.watches[motor_id].origin*1000),0,0,0,0)
                                          if drive == 5 else ZERO)
                profile = self.watches[motor_id].limits
                position = ''
                if drive != 2:
                    error = profile['csp_error' if drive == 5 else 'mit_error']
                    position = f" · 跟踪误差 ≤ {error:g} rad · 到位容差 ±{profile['tolerance']:g} rad"
                self.events.append(('message', f'ID{motor_id} {DRIVES[drive]} 已受理，等待 ACTIVE。'
                                    f"力矩上限 {profile['torque']:g} Nm{position}"
                                    f" · 无位移等待 {profile['stall']:g} s"))
            elif req:
                self.events.append(('message', f'ID{motor_id} 停机请求已接收；等待 IDLE 实际确认。'))
        self.last_rx = now

    def step(self, now, *, set_period=.020):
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
                self.outbox.append(packet(HELLO, seq=self.hello_seq, token=self.nonce))
                self.next_hello = now + .25
            return
        if now >= self.next_ping:
            self.send(PING)
            self.next_ping = now + .04
        if self.damping and now >= self.next_keep:
            self.send(KEEP_DAMPING)
            self.next_keep = now + .03
        if self.targets and not self.latched and now >= self.next_set:
            if self.native:
                mid, (drive, value) = next(iter(self.native.items()))
                self.send(DRIVE_SET, struct.pack('<BBh',mid,drive,value))
            else:
                self.send(SET, batch(self.targets))
            # Keep the group clock phase across scheduler jitter, never replay a backlog.
            if set_period < .020 and 0 <= now-self.next_set < .0015:
                self.next_set += set_period
            else:
                self.next_set = now + set_period


@dataclass(frozen=True)
class Action:
    name: str
    args: tuple = ()


def dispatch_action(core, a, now, ids):
    if ids:
        check_leg_action(core, a, now, ids, ready_subset=bool(member_mask(ids) & CAN3_MASK))
    if a.name == 'enable': core.enable(*a.args, now)
    elif a.name == 'drive_enable': core.enable(a.args[0],a.args[1],now,drive=a.args[2])
    elif a.name == 'drive_apply': core.manual_target(*a.args,now)
    elif a.name == 'kd': core.set_kd(*a.args, now)
    elif a.name == 'enable_all':
        queued, skipped = core.enable_many(a.args[0], a.args[1], now)
        if queued:
            core.events.append(('message',
                '全部使能请求已入队：ID' + '、'.join(map(str, queued)) +
                f'（零力矩，{a.args[1]:g} 秒；以表格 ACTIVE 为准）'))
        for mid, why in skipped:
            core.events.append(('message', f'ID{mid} 未入队：{why}'))
    elif a.name == 'apply': core.manual_target(a.args[0], 0, a.args[1], now)
    elif a.name == 'mode': core.request_mode(*a.args, now)
    elif a.name == 'disable': core.disable(*a.args, now)
    elif a.name == 'select' and core.token: core.send(SELECT, bytes([a.args[0]]))


def tx_summary(wire):
    kind = wire[3]
    data = wire[14:-2]
    command = dict(op={DRIVE_SET:'原生目标', ENABLE:'使能', SET:'目标', STOP:'锁存停机', DISABLE:'失能',
                       MODE:'切换模式', SET_KD:'整组 Kd'}[kind],
                   sequence=HEADER.unpack_from(wire)[4], time_ns=time.time_ns())
    if kind in (ENABLE, DISABLE):
        command['id'] = data[0]
        if kind == ENABLE:
            command['drive'] = DRIVES[data[1] if len(data)>1 else 0]
            if len(data)==14:
                command['speed_limits'] = dict(zip(guards.SPEED_KEYS,(x/1000 for x in struct.unpack('<6H',data[2:]))))
    elif kind == DRIVE_SET:
        mid,drive,value = struct.unpack('<BBh',data)
        command.update(id=mid,drive=DRIVES[drive],reference=value/1000)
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


class SessionLog(threading.Thread):
    """Optional disk writer. Serial I/O never waits for disk space or a flush."""
    def __init__(self, root, info, events, folder=None):
        super().__init__(name='Robot14Log', daemon=True)
        self.shared = folder is not None
        self.folder = folder or root / ('robot14-tuning-' + datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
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
            self.folder.mkdir(parents=True, exist_ok=self.shared)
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
    def __init__(self, port, log_root, serial_factory=None, *, leg_ids=None, auto_record=False):
        self.auto_record = bool(leg_ids) or auto_record
        self.leg_ids = checked_ids(leg_ids) if leg_ids is not None else None
        self.relay = None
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
        core = Controller(time.monotonic(), grouped=len(self.leg_ids or ()) > 7)
        confirmed = False
        closing = None
        needed_stop = False
        journal = diag.Journal(None)
        expected = member_mask(self.leg_ids) if self.leg_ids else 0
        recorder = None
        auto_record = self.auto_record
        folder = None
        try:
            if auto_record:
                folder = self.log_root / ('robot14-tuning-' + datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
                folder.mkdir(parents=True)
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
            if self.leg_ids and sys.platform.startswith('linux'):
                try:
                    from ros_fsm7.relay import Relay
                    self.relay = Relay(folder, self.events, expected)
                except Exception as exc:
                    self.events.put(('ros', 'ROS 2 共享未启动 · '+str(exc)))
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
                        dispatch_action(core, a, now, self.leg_ids)
                    except (ValueError, TypeError) as exc:
                        core.events.append(('message', str(exc)))
                if auto_record and core.info and closing is None and self.record_requests.empty():
                    self.set_recording(True)
                if not self.record_requests.empty() and closing is None:
                    if self.record_requests.get_nowait():
                        if core.info and (not recorder or recorder.finished.is_set()):
                            info = dict(core.info, port=self.port, host_nonce=core.nonce, protocol=1)
                            try:
                                writer = SessionLog(self.log_root, info, self.events, folder if auto_record else None)
                                auto_record = False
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
                fault = diag.describe(core, expected)
                change = journal.change(fault)
                if change:
                    self.events.put(('fault', change))
                    if journal.error:
                        self.events.put(('ros','故障记录写入失败 · '+journal.error))
                if self.relay and core.token:
                    local = [tx_summary(w) for w in core.outbox
                             if w[3] in (ENABLE, SET, DRIVE_SET, STOP, DISABLE, MODE, SET_KD)]
                    self.relay.push(core, parser.bad, now, fault, change, local)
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
            if recorder:
                recorder.finished.set()
                recorder.join()
            self.events.put(('closed', '全部停机已确认' if confirmed else
                             '连接已关闭；无本窗口受控电机' if not core.owns and not needed_stop and not core.latched else
                             '连接已关闭；物理停机未确认，请检查急停 / 供电，勿认为电机已停稳'))
