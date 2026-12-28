"""Simulation-time change-of-direction confirmation for Nav2 commands."""
from vehicle_core.model import STOP


class DirectionGuard:
    def __init__(self, hold_seconds=0.10):
        self.hold_ns = round(hold_seconds * 1e9)
        self.signs = [0, 0, 0]
        self.pending = [None, None, None]
        self.last = None
        self.brakes = self.reversals = 0

    def filter(self, stamp, command):
        if self.last is not None and stamp < self.last:
            raise ValueError('navigation command time regressed')
        if self.last is not None and stamp - self.last > 200000000:
            self.pending = [None, None, None]
        self.last = stamp
        blocked = False
        for index, (value, threshold) in enumerate(zip(command.vector, (0.015, 0.015, 0.04), strict=True)):
            if abs(value) < threshold:
                self.pending[index] = None
                continue
            sign = 1 if value > 0 else -1
            if not self.signs[index] or self.signs[index] == sign:
                self.signs[index] = sign
                self.pending[index] = None
                continue
            if self.pending[index] is None:
                self.pending[index] = stamp
            if stamp - self.pending[index] < self.hold_ns:
                blocked = True
            else:
                self.signs[index] = sign
                self.pending[index] = None
                self.reversals += 1
        if blocked:
            self.brakes += 1
            return STOP
        return command


class AdaptiveGuard:
    """Scale Nav2 demand as a unit, preserving curvature and immediate stop authority."""
    def __init__(self, settings):
        self.enabled = settings.get('adaptive_control', settings.get('low_rtf',False))
        self.hold = settings.get('reversal_confirm_s',.1)
        self.guard = DirectionGuard(self.hold)
        self.rtf = None
        self.scale = 1.
        self.flips = []
        self.signs = [0,0,0]
        self.last = None
        self.last_in = None
        self.last_out = STOP
        self.oscillating = False

    def reset_direction(self):
        self.guard.pending = [None]*3
        self.guard.signs = [0]*3
        self.flips.clear()
        self.signs = [0]*3
        self.oscillating = False

    def observe(self, rtf):
        if rtf>0:
            self.rtf = rtf if self.rtf is None else .7*self.rtf+.3*rtf

    def filter(self, stamp, command):
        if not self.enabled:
            return self.guard.filter(stamp,command)
        if stamp==self.last:
            if command==STOP:
                self.last_in = self.last_out = STOP
                return self.last_out
            # 低 RTF 下同一仿真戳内会到多条不同指令（mobile 版无此冲突检查，顺序放行）：
            # 落回正常路径按 dt=0 处理，由限加速度逻辑消化（12-16 目标机修复，快照缺失）
            pass
        dt = min(.2,(stamp-self.last)/1e9) if self.last is not None else .05
        if dt<0:
            raise ValueError('navigation command time regressed')
        self.last, self.last_in = stamp, command
        for i,(v,eps) in enumerate(zip(command.vector,(.015,.015,.04), strict=True)):
            if abs(v)>eps:
                sign = 1 if v>0 else -1
                if self.signs[i]*sign<0:
                    self.flips.append(stamp)
                self.signs[i] = sign
        self.flips = [t for t in self.flips if stamp-t<=1_500_000_000]
        self.oscillating = len(self.flips)>=3
        target = 1. if self.rtf is None else min(1.,max(.55,.45+2*self.rtf))
        if self.oscillating:
            target = min(target,.45)
        self.scale += max(-1.5*dt,min(.2*dt,target-self.scale))
        self.guard.hold_ns = round(1e9*min(.2,self.hold+(.07 if self.oscillating else 0.)))
        self.last_out = self.guard.filter(stamp,command).scale(self.scale)
        return self.last_out

    def stats(self):
        return dict(rtf_filtered=self.rtf,nav_scale=self.scale,oscillating=self.oscillating,
                    reversal_brakes=self.guard.brakes,confirmed_reversals=self.guard.reversals)
