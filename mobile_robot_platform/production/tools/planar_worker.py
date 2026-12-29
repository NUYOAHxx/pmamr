"""One isolated ROS run. Closing the Studio pipe cancels the whole node group."""
import base64
import json
import struct
import zlib
import os
from pathlib import Path
import select
import signal
import subprocess
import sys
import tempfile
from threading import Condition, Thread
import time


class LiveWriter:
    """One writer per simulation. Drop superseded display frames, never simulation samples."""
    def __init__(self, output):
        self.output = output
        self.pending = {}
        self.ready = Condition()
        self.closing = False
        self.error = None
        self.plan_revision = None
        self.thread = Thread(target=self._run, name='planar-display', daemon=True)

    def __enter__(self):
        if self.output:
            self.thread.start()
        return self

    def submit(self, channel, payload):
        # Retain only the latest frame per channel, independent of disk latency.
        with self.ready:
            if self.error:
                raise RuntimeError(f'Live display failed: {self.error}') from self.error
            self.pending[channel] = payload
            self.ready.notify()

    def _write(self, suffix, *chunks):
        dest = self.output.with_suffix(suffix)
        tmp = dest.with_suffix(dest.suffix+'.tmp')
        with tmp.open('wb') as stream:
            for chunk in chunks:
                stream.write(chunk)
        tmp.replace(dest)

    def _run(self):
        try:
            while True:
                with self.ready:
                    self.ready.wait_for(lambda: self.pending or self.closing)
                    if not self.pending:
                        return
                    batch, self.pending = self.pending, {}
                for channel, payload in batch.items():
                    if channel == 'live':
                        state, points = payload
                        rev = state.get('plan_revision')
                        if rev and rev != self.plan_revision:
                            plan = dict(revision=rev, plan=points)
                            self._write('.plan.json', json.dumps(plan, allow_nan=False).encode())
                            self.plan_revision = rev
                        self._write('.live.json', json.dumps(state, allow_nan=False).encode())
                    else:
                        self._write('.'+channel+'.grid', *payload)
        except Exception as exc:
            with self.ready:
                self.error = exc

    def __exit__(self, kind, value, traceback):
        if not self.output:
            return
        with self.ready:
            self.closing = True
            self.ready.notify()
        self.thread.join(timeout=3)
        if kind is None:
            if self.thread.is_alive():
                raise TimeoutError('Live display did not finish writing')
            if self.error:
                raise RuntimeError(f'Live display failed: {self.error}') from self.error


def grid_image(raw):
    """Indexed PNG in image row order, with RViz's costmap color scheme."""
    width, height, resolution, x, y, yaw = struct.unpack('!IIdddd', raw[:40])
    if not width or not height or len(raw) != 40 + width * height:
        raise ValueError('Invalid occupancy grid')
    def chunk(tag, data):
        return struct.pack('!I', len(data)) + tag + data + struct.pack('!I', zlib.crc32(tag + data))
    colors = bytearray(768)
    for i in range(1, 99):
        red = 255 * i // 100
        colors[3*i:3*i+3] = bytes((red, 0, 255-red))
    colors[297:303] = bytes((0,255,255, 255,0,255))
    pixels = b''.join(b'\0' + raw[end-width:end] for end in range(len(raw), 40, -width))
    png = (b'\x89PNG\r\n\x1a\n' + chunk(b'IHDR', struct.pack('!IIBBBBB', width,height,8,3,0,0,0))
           + chunk(b'PLTE', colors) + chunk(b'tRNS', bytes([0]+[255]*100+[0]*155))
           + chunk(b'IDAT', zlib.compress(pixels, 1)) + chunk(b'IEND', b''))
    return dict(width=width*resolution, height=height*resolution, origin=[x,y,yaw],
                cells=[width,height], resolution=resolution,
                image='data:image/png;base64,'+base64.b64encode(png).decode('ascii'))


def live_update(payload, plan_file, sent_revision):
    """Send the plan once per revision even when the producer outruns this reader."""
    state = json.loads(payload)
    revision = state.get('plan_revision')
    if revision is None or revision == sent_revision:
        return payload, sent_revision
    plan = json.loads(plan_file.read_text()) if revision else {'revision': 0, 'plan': []}
    if plan['revision'] != revision:
        # The next atomic snapshot will reference the newer path.
        return None, sent_revision
    state['plan'] = plan['plan']
    return json.dumps(state), revision


def changed_grid(path, cache):
    """Poll only metadata until LiveWriter atomically replaces this grid.

    A fresh publication may still have identical cells. Compare the entire
    frame, including origin and resolution, before spending time encoding it.
    """
    try:
        stat = path.stat()
    except FileNotFoundError:
        return None
    revision = stat.st_dev, stat.st_ino, stat.st_mtime_ns, stat.st_ctime_ns, stat.st_size
    previous, last = cache.get(path, (None, None))
    if previous == revision:
        return None
    raw = path.read_bytes()
    cache[path] = revision, raw
    return raw if raw != last else None


def adopt_orphans():
    """A Docker exec parent can outlive a cancelled launch even when PID 1 never waits."""
    if sys.platform != 'linux':
        return False
    import ctypes
    libc = ctypes.CDLL(None, use_errno=True)
    # PR_SET_CHILD_SUBREAPER is per process. Only this dedicated worker adopts nodes.
    return libc.prctl(36, 1, 0, 0, 0) == 0


def finish_group(proc, subreaper):
    """Let the simulator's finally blocks reap Nav2. Bound hung DDS shutdown."""
    if proc.poll() is None:
        try:
            proc.send_signal(signal.SIGINT)
            proc.wait(timeout=3.5)
        except (ProcessLookupError, subprocess.TimeoutExpired):
            pass
    try:
        os.killpg(proc.pid, signal.SIGKILL)
    except ProcessLookupError:
        pass
    proc.wait()
    if subreaper:
        deadline = time.monotonic()+1.
        while time.monotonic() < deadline:
            try:
                if os.waitpid(-1, os.WNOHANG)[0] == 0:
                    time.sleep(.01)
            except ChildProcessError:
                break


def main():
    subreaper = adopt_orphans()
    # A direct SIGTERM normally bypasses Python's finally blocks. Stop on
    # the next poll instead so finish_group can still reap the ROS processes.
    cancelled = False

    def cancel(_signum, _frame):
        nonlocal cancelled
        cancelled = True
    with tempfile.TemporaryDirectory() as folder:
        path = Path(folder)/'trace.json'
        live = path.with_suffix('.live.json')
        log = path.with_suffix('.log')
        args = sys.argv[1:]
        trace_only = '--trace-only' in args
        if '--project-stdin' in args:
            args.remove('--project-stdin')
            file = Path(folder)/'project.json'
            file.write_text(sys.stdin.readline(32000000))
            args.extend(['--project-file', str(file)])
        signal.signal(signal.SIGTERM, cancel)
        with log.open('w') as output:
            proc = subprocess.Popen([sys.executable, '-m', 'tools.nav2_planar', *args, '--output', str(path)],
                                    stdin=subprocess.DEVNULL, stdout=output, stderr=output, start_new_session=True)
            deadline = time.monotonic()+(260 if '--project-file' in args else 145)
            last_live = sent_revision = None
            # Only credit actual paced post-navigation steps. A stalled worker
            # keeps the same deadline. Tracking/action timeouts never change.
            paced = 0.

            def forward_pose():
                nonlocal last_live, sent_revision, paced
                if not live.exists():
                    return
                payload = live.read_text()
                if payload == last_live:
                    return
                update, sent_revision = live_update(payload, path.with_suffix('.plan.json'), sent_revision)
                if update is not None:
                    last_live = payload
                    if '"maneuver_s"' in payload:
                        paced = min(420., json.loads(payload)['maneuver_s'])
                    print('LIVE '+update, flush=True)

            grids = {}
            next_grid = 0.
            try:
                while proc.poll() is None:
                    if cancelled or select.select([sys.stdin], [], [], 1 / 60)[0] or time.monotonic() >= deadline + paced:
                        return 124
                    if trace_only:
                        continue
                    if time.monotonic() >= next_grid:
                        next_grid = time.monotonic() + .1
                        for scope in ('global', 'local'):
                            grid = path.with_suffix('.'+scope+'.grid')
                            raw = changed_grid(grid, grids)
                            if raw is not None:
                                print('GRID '+scope+' '+json.dumps(grid_image(raw)), flush=True)
                    forward_pose()
                if not trace_only:
                    forward_pose()  # LiveWriter flushed before exit, even between polls.
            finally:
                finish_group(proc, subreaper)
        if path.exists():
            print('TRACE '+path.read_text(), flush=True)
        if proc.returncode:
            # Include the controller warnings before the Python traceback.
            with log.open('rb') as failed:
                failed.seek(max(0, log.stat().st_size - 16384))
                print(failed.read().decode('utf-8', errors='replace'), file=sys.stderr)
        return proc.returncode


if __name__ == '__main__':
    sys.exit(main())
