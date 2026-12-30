"""Robot14 stop, feedback and fault telemetry. No ROS or serial dependencies."""
from datetime import datetime
import json
from pathlib import Path

# RS00 (261009) and RS10P (261016), CAN feedback types 2 and 21.
FEEDBACK = {0:'欠压', 1:'驱动故障', 2:'过温', 3:'磁编码器故障', 4:'堵转过载', 5:'未标定'}
FAULTS = {0:'电机过温', 1:'驱动芯片故障', 2:'欠压', 3:'过压', 4:'B 相过流', 5:'C 相过流',
          7:'编码器未标定', 8:'硬件识别故障', 9:'位置初始化故障', 14:'堵转过载', 16:'A 相过流'}
WARNINGS = {0:'电机过温预警'}
FSM = {1:'本地自检失败', 2:'自检超时', 3:'模式切换超时'}
REJECT = ('未说明', '数据长度异常', '成员掩码不匹配', '已锁存停机', '指令参数无效',
          '电机阶段不允许', '使能握手期间目标非零', '未收到反馈', '反馈过期', '估算力矩超限', '目标应用失败',
          '原生目标 ID 不在清单', '控制权或电机掩码不匹配', '状态机切换中或不在调试模式',
          '驱动模式不匹配', '未收到使能许可', '指令续约超时', '速度目标超过本轴设定上限',
          'CSP 相对行程超过 1 rad', 'CSP 目标与反馈差超过 1 rad', '位置数据非有限值',
          '未收到原生反馈', '原生反馈过期', '电机处于待机或故障', '原生握手期间目标非零',
          '原生控制已锁存', '原生目标长度错误')


def bits(value, names):
    labels = [names.get(i, f'未知位 {i}') for i in range(value.bit_length()) if value & (1 << i)]
    return '、'.join(labels) + f' (0x{value:02X})'


def reject_text(reason):
    return REJECT[reason] if reason < len(REJECT) else f'未知拒绝码 {reason}'


def describe(c, expected=0):
    f, h = c.fsm or {}, c.health
    reasons = []
    if c.stop_detail:
        reasons.append(c.stop_detail)
    if c.host_stop:
        reasons.append(c.host_stop)
    if c.rejection:
        reasons.append(c.rejection)
    mask = f.get('members', 0)
    if expected and mask and expected != mask:
        reasons.append(f'固件成员不匹配，收到 0x{mask:04X}，需要 0x{expected:04X}')
    fault = f.get('fault', 0)
    missing = []
    if fault:
        reasons.append(FSM.get(fault, f'状态机故障 {fault}'))
        missing = [i+1 for i in range(14) if mask & ~f['acks'] & (1 << i)]
        if missing:
            reasons.append('未确认 ID ' + '、'.join(map(str, missing)))
    for idx, bus in enumerate(h.get('can', ()), 1):
        if bus[2]:
            reasons.append(f'CAN{idx} Bus-Off 已记录')
    motors = []
    for i,n in sorted(c.nodes.items()):
        if not (n['faults'] or n['fault_word'] or n['warning_word']):
            continue
        motors.append({k:n[k] for k in ('id','bus','model','faults','fault_word','warning_word')})
        label = f"CAN{n['bus']} ID {i} {n['model']}"
        for key, table in [('faults',FEEDBACK), ('fault_word',FAULTS), ('warning_word',WARNINGS)]:
            if n[key]:
                reasons.append(label+' '+bits(n[key],table))
    if (c.latched or f.get('state')=='FAULT_LOCKED') and not c.stop_detail:
        reasons.append('已锁存，未收到板端停机码')
    if not reasons:
        return None
    return dict(summary=' · '.join(reasons), stop_code=c.stop_code, source=c.stop_source,
                fsm_fault=fault, missing=missing, motors=motors, latched=c.latched,
                stop_pending=h.get('stop_pending'), board_ms=h.get('stamp'))


class Journal:
    """Record transitions once, keeping the detailed event for late subscribers."""
    def __init__(self, folder):
        self.path = Path(folder)/'faults.jsonl' if folder else None
        self.previous = None
        self.latest = None
        self.error = None

    def change(self, fault):
        key = fault['summary'] if fault else None
        if key == self.previous:
            return None
        self.previous = key
        self.latest = dict(fault or {'summary':'当前诊断已清除'}, active=bool(fault),
                           time=datetime.now().isoformat(timespec='milliseconds'))
        if self.path:
            try:
                with self.path.open('a', encoding='utf-8') as stream:
                    stream.write(json.dumps(self.latest,ensure_ascii=False)+'\n')
            except OSError as exc:
                self.error = str(exc)
                self.path = None
        return self.latest
