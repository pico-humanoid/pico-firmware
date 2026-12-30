"""Observe MIT position holds and CSP targets. No device or ROS dependencies."""

DEFAULT_TOLERANCE = .010


def within_tolerance(error_rad, tolerance):
    """Use the same inclusive endpoints for live feedback and trial results."""
    return abs(error_rad) <= tolerance + 1e-9


class PositionFeedback:
    def __init__(self, tolerance=DEFAULT_TOLERANCE):
        self.tolerance = tolerance
        self.key = None

    def update(self, now, node, command):
        # Use the requested milliradians. The MCU echo can truncate by 1 mrad.
        drive = node.get('drive', 0) if node else None
        if (not node or node['phase'] != 'ACTIVE' or not node['flags'] & 4
                or node['fb_age'] > 100 or not command or drive not in (0, 5)
                or node.get('faults') or node.get('fault_word')
                or (drive == 0 and (command[3] <= 0 or command[1] != 0))):
            self.key = None
            return None
        goal = command[0]
        echo, velocity, _, kp, _ = node['target']
        pos = round(node['p'] * 1000)
        error = goal - pos
        key = (node['id'], drive, goal)
        stable = False
        if abs(echo - goal) > 1 or (drive == 0 and (velocity or kp <= 0 or abs(kp - command[3]) > 1)):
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
            if not within_tolerance(error / 1000, self.tolerance):
                self.in_band = None
                if now - self.start < .5:
                    status = '跟踪中'
                elif self.high - self.low <= 2:
                    status = '未跟上，位置变化很小'
                else:
                    status = '误差超出容差'
            else:
                if self.in_band is None:
                    self.in_band = now
                stable = now - self.in_band >= .25
                status = '已到位，误差稳定' if stable else '进入容差带'
        label = (f"ID {node['id']}  {status}  ·  目标 {goal/1000:.3f}  "
                 f"反馈 {pos/1000:.3f}  误差 {error/1000:+.3f} rad  ·  "
                 f"容差 ±{self.tolerance:g} rad  ·  力矩 {node['t']:.3f} Nm")
        return dict(id=node['id'], goal_mrad=goal, echo_mrad=echo, error_mrad=error,
                    tolerance_rad=self.tolerance, settled=stable, status=status, label=label)
