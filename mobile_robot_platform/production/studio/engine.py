"""Local Kit startup and single-flight scene operations for Studio."""
import os
from pathlib import Path
import re
import socket
import subprocess
from threading import Lock, Thread
from time import monotonic

from fastapi import HTTPException

from .bridge import ENDPOINT


class Engine:
    def __init__(self, store, launcher):
        self.runs = store.runs
        self.launcher = launcher.expanduser().resolve(strict=True) if launcher else None
        if self.launcher and (not self.launcher.is_file() or not os.access(self.launcher, os.X_OK)):
            raise ValueError('请用 --isaac-sim 指定可执行的 isaac-sim.sh')
        self.log = store.db.parent / 'isaac-startup.log'
        self.process = None
        self.lock = Lock()
        self.operation = None
        self.error = ''
        self.error_run = ''
        self.started = self.loading_since = None

    def _endpoint_available(self):
        endpoint = self.runs / ENDPOINT
        if endpoint.is_symlink():
            return False
        if not endpoint.is_socket():
            return not endpoint.exists()
        # A stalled Kit still owns its datagram socket. Probe without sending
        # any RPC and leave stale socket removal to KitBridge under its lock.
        try:
            with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as probe:
                probe.connect(str(endpoint))
        except (ConnectionRefusedError, FileNotFoundError):
            return True
        except OSError:
            return False
        return False

    def launch(self):
        with self.lock:
            if not self.launcher:
                raise HTTPException(409, '请在启动 Studio 时配置 --isaac-sim')
            if self.process and self.process.poll() is None:
                return {'started': False}
            if self.operation or not self._endpoint_available():
                raise HTTPException(409, '当前目录已有引擎连接或正在处理试验，请检查现有进程')
            extensions = Path(__file__).resolve().parents[1] / 'exts'
            # Only the operator-supplied executable and fixed Studio arguments are allowed.
            # ROS 域必须与容器 station 一致（本机约定 98，见 start_station.sh）：Kit 落默认域
            # 0 会复现"实车压测 0/8 全灭"的域失配断链。中文字体旗标按 start_kit.sh 口径，
            # 由 MRP_FONT 指向 CJK ttc 时才加（面板中文否则变方块）。
            font = os.environ.get('MRP_FONT', '')
            region = extensions / 'mrp.fullkit/fonts/cjk_region.txt'
            kit_args = [str(self.launcher), '--ext-folder', str(extensions), '--enable', 'mrp.fullkit']
            if font and Path(font).is_file() and region.is_file():
                kit_args += [f'--/app/font/file={font}', f'--/app/font/customFontPath={font}',
                             f'--/app/font/customRegionFiles/0={region}']
            fd = os.open(self.log, os.O_CREAT | os.O_WRONLY | os.O_TRUNC | os.O_NOFOLLOW, 0o600)
            with os.fdopen(fd, 'wb') as log:
                self.process = subprocess.Popen(
                    kit_args,
                    cwd=self.launcher.parent, stdin=subprocess.DEVNULL, stdout=log,
                    stderr=subprocess.STDOUT, start_new_session=True,
                    env=dict(os.environ, MRP_STUDIO='1', MRP_RUNS=str(self.runs),
                             ROS_DOMAIN_ID=os.environ.get('ROS_DOMAIN_ID') or '98'))
            self.loading_since = None
            self.started = monotonic()
            self.error = ''
            return {'started': True}

    def startup_phase(self):
        if (self.runs / ENDPOINT).is_socket():
            return '桥接已创建，等待引擎响应'
        try:
            with self.log.open('rb') as f:
                f.seek(max(0, os.fstat(f.fileno()).st_size - 16384))
                text = f.read(16384).decode(errors='replace')
            if 'app ready' in text.lower() or 'Simulation App Startup Complete' in text:
                return '应用已就绪，等待 Studio 扩展连接'
            modules = re.findall(r'\[ext: ([\w.\-]+)\] startup', text)
            if modules:
                return '正在初始化扩展 · ' + modules[-1][:80]
        except OSError:
            pass
        return '进程已启动，等待 Kit 初始化'

    def submit(self, command, control):
        with self.lock:
            if self.operation:
                raise HTTPException(409, '正在处理场景，请勿重复提交')
            self.operation = dict(run=command.run, phase='正在核对试验输入和服务状态')
            self.loading_since = monotonic()
            self.error = ''

        def sent():
            with self.lock:
                self.operation['phase'] = '等待引擎打开或复用场景并回复' if command.action != 'attach' else '等待引擎挂载试验'

        def work():
            error = ''
            try:
                control(command, sent)
            except HTTPException as exc:
                error = str(exc.detail)
            except Exception as exc:
                error = str(exc) or '场景操作未完成，请核对引擎状态'
            finally:
                with self.lock:
                    self.operation = None
                    self.error = error
                    self.error_run = command.run
        Thread(target=work, daemon=True, name='studio-scene').start()
        return {'accepted': True}

    def status(self, probe):
        with self.lock:
            working = bool(self.operation)
        # A synchronous Kit open can stall its update thread. Do not queue extra probes then.
        state = {'online': False} if working else probe()
        with self.lock:
            now = monotonic()
            online = state['online']
            running = self.process is not None and self.process.poll() is None
            state['launch_configured'] = bool(self.launcher)
            state['can_launch'] = bool(self.launcher and not running and not online and not self.operation
                                       and self._endpoint_available())
            if online:
                self.started = None
            if self.operation:
                # A different browser may have started a load while the probe was in flight.
                state = {'online': False, 'launch_configured': bool(self.launcher)}
                state.update(operation=self.operation.copy(), message=self.operation['phase'])
            elif state.get('loading') or state.get('pending'):
                if self.loading_since is None:
                    self.loading_since = now
            elif online:
                self.loading_since = None
                if state.get('controlled'):
                    self.error = ''
            elif running and self.started is not None:
                state.update(starting=True, message=self.startup_phase(), elapsed=int(now - self.started))
            elif self.started is not None and not running:
                state['launch_failed'] = True
                state['message'] = f'启动进程已退出（{self.process.returncode}），请查看 {self.log.name}'
            if self.loading_since is not None and not self.error and not online and not self.operation:
                state['waiting'] = True
                state['message'] = '等待引擎恢复响应，正在复核场景状态'
            if self.loading_since is not None:
                state['elapsed'] = int(now - self.loading_since)
            if self.error:
                state['load_error'] = self.error
                state['error_run'] = self.error_run
            return state
