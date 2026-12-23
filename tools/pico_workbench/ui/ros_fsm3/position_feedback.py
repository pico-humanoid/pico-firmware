"""Observe a held position from the standalone bridge. Never issues commands."""


class PositionFeedback:
    def __init__(self):
        self.key = None

    def update(self, now, node, command):
        # Both arrays use the Robot14 wire units. The MCU truncates its float
        # echo to milliradians, so use the original integer for the error.
        if (not node or node['phase'] != 'ACTIVE' or not node['flags'] & 4
                or node['fb_age'] > 100 or not command or command[3] <= 0
                or command[1] != 0):
            self.key = None
            return None
        goal = command[0]
        echo, velocity, _, kp, _ = node['target']
        pos = round(node['p'] * 1000)
        error = goal - pos
        key = (node['id'], goal)
        if abs(echo - goal) > 1 or velocity or kp <= 0 or abs(kp - command[3]) > 1:
            self.key = None
            status = '等待板端目标'
        else:
            if self.key != key or now - self.last > .15:
                self.key = key
                self.start = now
                self.low = self.high = pos
                self.in_band = None
            self.last = now
            self.low = min(pos, self.low)
            self.high = max(pos, self.high)
            if abs(error) > 5:
                self.in_band = None
                if now - self.start < .5:
                    status = '跟踪中'
                elif self.high - self.low <= 2:
                    status = '未跟上，位置变化很小'
                else:
                    status = '误差超出 ±0.005 rad'
            else:
                if self.in_band is None:
                    self.in_band = now
                status = '误差稳定在容差内' if now - self.in_band >= .25 else '进入容差带'
        label = (f"ID {node['id']}  {status}  ·  目标 {goal/1000:.3f}  "
                 f"反馈 {pos/1000:.3f}  误差 {error/1000:+.3f} rad  ·  力矩 {node['t']:.3f} Nm")
        return dict(id=node['id'], goal_mrad=goal, echo_mrad=echo, error_mrad=error,
                    status=status, label=label)
