"""Limit competing offline Nav2 worlds across batch scripts on one host."""
from contextlib import contextmanager
import hashlib
import os
from pathlib import Path
from math import isfinite
import time


@contextmanager
def admission(container, *, slots=2, spacing=2., directory=None):
    """One lock per active world, plus a short startup gate shared by all slots.

    Use OS locks, not a PID counter: a killed runner releases its lease. Time
    spent waiting is outside the ROS process, so action and heartbeat clocks
    remain unchanged. Interactive preemptible workers do not queue here.
    """
    if type(slots) is not int or slots < 1 or not isfinite(spacing) or spacing < 0.:
        raise ValueError('Invalid batch concurrency or startup spacing')
    if os.name != 'posix':
        yield
        return
    import fcntl
    key = hashlib.sha256(container.encode()).hexdigest()[:16]
    # Independent CLI tasks may use different per-run TMPDIR values.
    root = Path(directory or '/tmp') / f'mrp-batch-{os.getuid()}-{key}'
    root.mkdir(mode=0o700, exist_ok=True)
    if root.is_symlink() or root.stat().st_uid != os.getuid() or root.stat().st_mode & 0o077:
        raise RuntimeError('Unsafe batch lock directory')
    with (root/'launch').open('a+') as launch:
        fcntl.flock(launch, fcntl.LOCK_EX)
        while True:
            for n in range(slots):
                slot = (root/str(n)).open('a')
                try:
                    fcntl.flock(slot, fcntl.LOCK_EX | fcntl.LOCK_NB)
                except BlockingIOError:
                    slot.close()
                else:
                    break
            else:
                time.sleep(.1)
                continue
            break
        with slot:
            launch.seek(0)
            stamp = float(launch.read() or 0.)
            delay = stamp + spacing - time.monotonic()
            if 0 < delay <= spacing:
                time.sleep(delay)
            launch.seek(0)
            launch.truncate()
            launch.write(str(time.monotonic()))
            launch.flush()
            fcntl.flock(launch, fcntl.LOCK_UN)
            yield
