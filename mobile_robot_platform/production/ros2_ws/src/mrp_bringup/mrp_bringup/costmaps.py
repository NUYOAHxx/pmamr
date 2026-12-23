"""Lossy observation only. No disk access or raster work on the ROS executor."""
import base64
import json
import math
import os
from queue import Full, Queue
from tempfile import NamedTemporaryFile
from threading import Thread
import time


def snapshot(msg, robot, stamp, received):
    import numpy as np

    w, h = msg.info.width, msg.info.height
    if not (0 < w * h <= 16_777_216 and len(msg.data) == w * h and msg.info.resolution > 0):
        raise ValueError('unsupported dimensions')
    grid = np.frombuffer(msg.data, dtype=np.int8).reshape(h, w)
    if grid.min() < -1 or grid.max() > 100:
        raise ValueError('invalid occupancy')
    # Preserve thin obstacles, including the last partial block. -1 means all unknown.
    step = (max(w, h) + 383) // 384
    if step > 1:
        grid = np.maximum.reduceat(grid, np.arange(0, w, step), axis=1)
        grid = np.maximum.reduceat(grid, np.arange(0, h, step), axis=0)
    p, q = msg.info.origin.position, msg.info.origin.orientation
    yaw = math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))
    return dict(robot=robot, frame=msg.header.frame_id, stamp_ns=stamp, received=received,
                width=w, height=h, step=step, resolution=msg.info.resolution,
                origin=[p.x, p.y, yaw], cells=base64.b64encode(grid.tobytes()).decode('ascii'))


def scan_snapshot(scans, robot, stamp, received):
    # After paired validation/publication, preserve NaN (blind) separately from +Inf (no return).
    return dict(robot=robot,stamp_ns=stamp,received=received,
                scans={topic:[-1 if math.isnan(v) else None if v==math.inf else round(v,5)
                              for v in values] for topic,values in scans.items()})


class Costmaps:
    def __init__(self):
        self.pending = Queue(maxsize=3)
        self.reset()
        Thread(target=self._write, daemon=True, name='costmaps').start()

    def reset(self):
        self.next = {}
        self.last_stamp = {}
        self.generation = object()

    def submit(self, layer, folder, robot, stamp, msg):
        now = time.monotonic()
        if (now < self.next.get(layer, 0) or (layer != 'scans' and len(msg.data) > 16_777_216)
                or stamp <= self.last_stamp.get(layer, 0)):
            return
        self.last_stamp[layer] = stamp
        self.next[layer] = now + 1
        try:
            self.pending.put_nowait((self.generation, layer, folder, robot, stamp, msg, time.time()))
        except Full:
            pass

    def close(self):
        self.generation = None
        try:
            self.pending.put_nowait(None)
        except Full:
            pass  # The worker will see the closed generation after its current write.

    def _write(self):
        while self.generation is not None:
            item = self.pending.get()
            if item is None:
                return
            generation, layer, folder, robot, stamp, msg, received = item
            del item
            try:
                if generation is not self.generation:
                    continue
                data = (scan_snapshot if layer=='scans' else snapshot)(msg, robot, stamp, received)
                tmp = NamedTemporaryFile('w', dir=folder, delete=False)
                try:
                    with tmp:
                        json.dump(data, tmp, allow_nan=False)
                    if generation is self.generation:
                        os.replace(tmp.name, folder / f'costmap_{layer}.json')
                finally:
                    if os.path.exists(tmp.name):
                        os.unlink(tmp.name)
            except Exception:
                # A missing dependency, malformed sample or unwritable RUN must never stop navigation.
                continue
            finally:
                del msg
