"""Ordered GT log. Only frozen frame data crosses into the file writer."""
from collections import deque
from concurrent.futures import ThreadPoolExecutor
import json


class FrameLog:
    def __init__(self, stack, path, background, capacity=128):
        self.stream = stack.enter_context(path.open('x', encoding='utf-8'))
        self.capacity = capacity
        self.pending = deque()
        self.worker = None
        if background:
            self.worker = stack.enter_context(ThreadPoolExecutor(max_workers=1,thread_name_prefix='mrp_gt'))
            stack.callback(self.drain)

    def _write(self, frame):
        self.stream.write(json.dumps(frame,allow_nan=False)+'\n')
        self.stream.flush()

    def check(self):
        while self.pending and self.pending[0].done():
            self.pending.popleft().result()
        if len(self.pending) >= self.capacity:
            raise RuntimeError('GT recorder backlog exceeded capacity')

    def append(self, frame):
        # Channel replaces arrays at each tick. Never enqueue a mutable USD object.
        if self.worker is None:
            self._write(frame)
        else:
            self.check()
            self.pending.append(self.worker.submit(self._write,frame))

    def drain(self):
        while self.pending:
            self.pending.popleft().result()
