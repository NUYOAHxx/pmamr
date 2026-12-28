"""Necessary planar passage condition, independent of planner and controller."""
from functools import lru_cache
from math import ceil

import numpy as np


def _span_free(free, cells):
    # A disk centered anywhere in this cell hits a blocked cell up to `cells`
    # columns away in the same row. Treat outside the grid as occupied too.
    if not cells:
        return free
    result = np.zeros_like(free)
    if 2*cells < free.shape[1]:
        sums = np.cumsum(free, axis=1, dtype=np.int32)
        counts = sums[:, 2*cells:]
        counts[:, 1:] -= sums[:, :-2*cells-1]
        result[:, cells:-cells] = counts == 2*cells+1
    return result


def _flood(cells, start):
    """Flood horizontal runs with 8-connectivity, allowing even corner crossings."""
    h, w = cells.shape
    x, y = start
    pending = [(y, x, x+1)]
    while pending:
        y, lo, hi = pending.pop()
        if not 0 <= y < h:
            continue
        row = cells[y]
        while lo < hi:
            remaining = row[lo:hi] == 1
            if not remaining.any():
                break
            x = lo + int(remaining.argmax())
            before = row[:x][::-1] != 1
            left = x - int(before.argmax()) if before.any() else 0
            after = row[x:] != 1
            right = x + int(after.argmax()) if after.any() else w
            row[left:right] = 2
            if left:
                left -= 1
            if right < w:
                right += 1
            pending.extend(((y-1, left, right), (y+1, left, right)))
            lo = right


def _component(data, width, height, radius, x, y):
    free = np.frombuffer(data, dtype=np.uint8).reshape(height, width) == 1
    mask = _span_free(free, radius) & _span_free(free.T, radius).T
    if not mask[y, x]:
        return None
    cells = mask.view(np.uint8)
    _flood(cells, (x, y))
    cells.setflags(write=False)
    return cells


# Keep at most four small maps and their flood results (up to 12 MiB).
# Input bytes include all keepouts. Radius and start are in cell coordinates.
_cached_component = lru_cache(maxsize=4)(_component)


class Passage:
    """Overestimate free space. Disconnection proves blockage, connection proves nothing."""
    def __init__(self, grid, model, start, clearance):
        self.grid = grid
        self.model = model
        center, a, b = model.envelope_pose(model.base(start))
        self.diameter = 2*(min(a, b)+clearance)
        self.component = None
        if len(grid.data) > 16_000_000:
            return
        # Round down, including for values within floating-point noise of a cell boundary.
        radius = max(0, ceil(self.diameter/(2*grid.resolution))-1)
        x, y = grid.coordinates(center.x, center.y)
        if 0 <= x < grid.width and 0 <= y < grid.height:
            small = isinstance(grid.data, bytes) and len(grid.data) <= 1_500_000
            find = _cached_component if small else _component
            self.component = find(grid.data, grid.width, grid.height, radius, x, y)

    def blocked(self, target):
        if self.component is None:
            return False
        center, _, _ = self.model.envelope_pose(self.model.base(target))
        x, y = self.grid.coordinates(center.x, center.y)
        return (not (0 <= x < self.grid.width and 0 <= y < self.grid.height)
                or self.component[y, x] != 2)

    def warning(self):
        return (f'当前栅格中，连车体安全包络的内切圆（直径 {self.diameter*1000:.1f} mm）都无法从起点通过。'
                '请检查通道宽度、禁行区、未知区域和车辆尺寸，调整控制器无法打通该通道。')
