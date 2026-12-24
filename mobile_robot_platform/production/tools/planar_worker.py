"""One isolated ROS run. Closing the Studio pipe cancels the whole node group."""
import os
from pathlib import Path
import select
import signal
import subprocess
import sys
import tempfile
import time


def main():
    with tempfile.TemporaryDirectory() as folder:
        path = Path(folder)/'trace.json'
        live = path.with_suffix('.live.json')
        log = path.with_suffix('.log')
        args = sys.argv[1:]
        if '--project-stdin' in args:
            args.remove('--project-stdin')
            file = Path(folder)/'project.json'
            file.write_text(sys.stdin.readline(32000000))
            args.extend(['--project-file', str(file)])
        with log.open('w') as output:
            proc = subprocess.Popen([sys.executable, '-m', 'tools.nav2_planar', *args, '--output', str(path)],
                                    stdin=subprocess.DEVNULL, stdout=output, stderr=output, start_new_session=True)
            deadline = time.monotonic()+(260 if '--project-file' in args else 145)
            try:
                while proc.poll() is None:
                    if select.select([sys.stdin], [], [], .25)[0] or time.monotonic() >= deadline:
                        return 124
                    if live.exists():
                        print('LIVE '+live.read_text(), flush=True)
            finally:
                try:
                    os.killpg(proc.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
                proc.wait()
        if path.exists():
            print('TRACE '+path.read_text(), flush=True)
        if proc.returncode:
            print(log.read_text()[-1800:], file=sys.stderr)
        return proc.returncode


if __name__ == '__main__':
    sys.exit(main())
