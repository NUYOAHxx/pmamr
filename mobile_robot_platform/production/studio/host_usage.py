"""Read-only, on-demand Studio host counters. Missing providers return no samples."""
from pathlib import Path
import subprocess
from threading import Lock
from time import monotonic


def counters(root):
    cpu = memory = None
    try:
        values = list(map(int, (root / 'stat').read_text().splitlines()[0].split()[1:9]))
        cpu = (sum(values), values[3] + values[4])
    except (OSError, ValueError, IndexError):
        pass
    try:
        entries = {line.split(':')[0]: int(line.split()[1])
                   for line in (root / 'meminfo').read_text().splitlines()
                   if line.startswith(('MemTotal:', 'MemAvailable:'))}
        total, available = entries['MemTotal'], entries['MemAvailable']
        if 0 <= available <= total and total:
            memory = dict(used=(total - available) // 1024, total=total // 1024)
    except (OSError, ValueError, IndexError, KeyError):
        pass
    return cpu, memory


def gpu_usage():
    rows = []
    try:
        result = subprocess.run(['nvidia-smi', '--query-gpu=index,utilization.gpu,memory.used,memory.total',
                                 '--format=csv,noheader,nounits'], capture_output=True, text=True,
                                timeout=1.5, check=True)
    except (OSError, subprocess.SubprocessError, UnicodeError):
        return rows
    for line in result.stdout.splitlines():
        try:
            index, utilization, used, total = map(int, line.split(','))
        except ValueError:
            continue
        if 0 <= utilization <= 100 and 0 <= used <= total and total > 0:
            rows.append(dict(index=index, utilization=utilization, used=used, total=total))
    return rows


class HostUsage:
    def __init__(self):
        self.lock = Lock()
        self.previous = self.cached = None
        self.at = 0

    def sample(self):
        with self.lock:
            now = monotonic()
            if self.cached is not None and now - self.at < 2:
                return self.cached
            current, memory = counters(Path('/proc'))
            cpu = None
            if current and self.previous and now - self.at < 10:
                total, idle = (a - b for a, b in zip(current, self.previous, strict=True))
                if total > 0 and 0 <= idle <= total:
                    cpu = round(100 * (total - idle) / total, 1)
            self.previous, self.at = current, now
            self.cached = dict(cpu=cpu, memory=memory, gpus=gpu_usage())
            return self.cached
