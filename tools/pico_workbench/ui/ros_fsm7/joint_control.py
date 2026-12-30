"""Whole-roster MIT stream. All callbacks run on the bridge's serial executor."""
import json
import time

from std_msgs.msg import String
import robot14_model as m


class JointControl:
    def __init__(self, bridge, lease):
        self.b = bridge
        self.lease = lease
        self.period = .016
        self.owner = None
        self.tracking = False
        self.last_stamp = self.next_report = self.deadline = self.end = 0
        self.note = ''
        self.pub = None
        if bridge.mode != 'read':
            self.pub = bridge.create_publisher(String,bridge.prefix+'/joint_status',5)
            bridge.create_subscription(String,bridge.prefix+'/joint_command',self.command,5)

    def release(self, note):
        if self.owner:
            self.note = note
        self.owner = None
        self.tracking = False

    def ready(self, now):
        b = self.b
        c = b.core
        return bool(self.owner and b.valid(now) and not c.pending and not c.stopping
                    and not c.fsm.get('rc_owns_modes') and c.fsm['state']=='DEBUG_RESERVED'
                    and set(c.targets)==set(b.ids)
                    and all(m.fresh(c.nodes.get(i),now,True) and c.nodes[i]['drive']==0
                            for i in b.ids))

    def enable(self, owner, duration, now):
        b = self.b
        c = b.core
        if (self.owner or b.active or c.owns or c.kd_request or not b.valid(now)
                or c.fsm['state']!='ZERO_TORQUE' or c.fsm.get('rc_owns_modes')
                or not c.fsm['stopped'] or len(b.ids)<2):
            raise ValueError('需至少两轴、全组待机、反馈有效且无其他控制端')
        if type(duration) not in (int,float) or not 1 <= duration <= 60:
            raise ValueError('使能时长须为 1–60 秒')
        m.check_leg_action(c,m.Action('enable_all',(b.ids,duration)),now,b.ids)
        if any(c.profiles[i] is None for i in b.ids):
            raise ValueError('成员配置缺失')
        self.owner = owner
        self.end = now + duration
        self.arm_timeout = now + 1.5
        queued, skipped = c.enable_many(b.ids,duration,now)
        if skipped or tuple(queued)!=b.ids:
            raise ValueError('组使能失败，取消所有请求')
        self.note = '等待全部 MIT 使能确认'

    def target(self, rows, now):
        b = self.b
        c = b.core
        if not self.ready(now):
            raise ValueError('全组尚未 ACTIVE 或反馈失效')
        if not isinstance(rows,list) or len(rows)!=len(b.ids):
            raise ValueError('目标行数不匹配')
        checked = {}
        for mid,row in zip(b.ids,rows):
            try:
                if not isinstance(row,list) or len(row)!=5 or any(type(v) not in (int,float) for v in row):
                    raise ValueError('每轴需要五个数值')
                m.ros_target(row,c.nodes[mid]['p'],mid,c.info['signature'],c.profiles[mid]['mit_speed'])
                checked[mid] = c.checked_target(mid,row,now)
            except (TypeError,ValueError,OverflowError) as exc:
                raise ValueError(f'ID {mid} · {exc}') from exc
        # No partial assignment and no bypass of the serial pacing deadline.
        c.targets = checked
        self.tracking = True
        self.note = '全组目标已校验'

    def command(self, msg):
        b = self.b
        now = time.monotonic()
        owner = None
        try:
            data = json.loads(msg.data)
            if not isinstance(data,dict) or data.get('session')!=b.session:
                return
            op = data.get('op')
            if op=='stop':
                b.halt('ROS 2 多关节锁存停机')
                return
            owner = data.get('client')
            if not isinstance(owner,str) or not owner.strip() or len(owner)>64:
                raise ValueError('需要客户端标识')
            if self.owner and self.owner!=owner:
                raise ValueError('其他客户端已占用')
            stamp = data['ns']
            received = time.time_ns()
            if type(stamp)!=int or stamp<=self.last_stamp or not 0<=received-stamp<self.lease*1e9:
                raise ValueError('多关节命令过期或乱序')
            age = (received-stamp)/1e9
            ids = data['ids']
            if not isinstance(ids,list) or any(type(i)!=int for i in ids) or tuple(ids)!=b.ids:
                raise ValueError('ID 必须严格匹配固件清单及升序')
            if self.owner and (now>=self.deadline or now>=self.end):
                raise ValueError('组控制已过期')
            if op=='enable':
                self.enable(owner,data['duration'],now)
            elif not self.owner:
                raise ValueError('请先整组使能')
            elif op=='standby':
                b.core.request_mode(m.STANDBY,now)
                self.release('待机')
            elif op=='target':
                self.target(data['values'],now)
            elif op!='hold' or self.tracking:
                raise ValueError('跟踪期间只能用完整目标续约')
            self.last_stamp = stamp
            self.deadline = now+self.lease-age
        except (KeyError,ValueError,TypeError,OverflowError,RecursionError) as exc:
            self.note = str(exc)
            if self.owner and self.owner==owner:
                b.halt(self.note)

    def check(self, now):
        if not self.owner:
            return
        b = self.b
        c = b.core
        if c.latched or not c.owns:
            self.release('控制已撤销')
        elif now>=self.deadline:
            b.halt('多关节续约超时')
        elif c.fsm and c.fsm.get('rc_owns_modes'):
            b.halt('遥控接管，撤销多关节控制')
        elif now>=self.arm_timeout and not self.ready(now):
            b.halt('整组使能超时或反馈失效')
        elif (not b.health or m.bus_fault(b.health['can'],b.ids) or
              any(n['faults'] or n['fault_word'] or n['phase']=='FAULT' for n in c.nodes.values())
              or (self.tracking and not self.ready(now))):
            b.halt('多关节通信、状态或反馈异常')
        elif now>=self.end:
            try:
                c.request_mode(m.STANDBY,now)
                self.release('使能时长已到，已请求待机')
            except ValueError:
                b.halt('到期无法请求待机')

    def publish(self, now):
        if not self.pub or now<self.next_report:
            return
        self.next_report = now+.02 if self.owner else now+.10
        b = self.b
        state = dict(session=b.session,ids=b.ids,client=self.owner,ready=self.ready(now),
                     tracking=self.tracking,last_ns=self.last_stamp,note=self.note,
                     latched=b.core.latched,period_ms=round(self.period*1000))
        self.pub.publish(String(data=json.dumps(state,ensure_ascii=False)))
