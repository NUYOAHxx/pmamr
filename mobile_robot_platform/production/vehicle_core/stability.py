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
        for index, (value, threshold) in enumerate(zip(command.vector, (0.015, 0.015, 0.04))):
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
