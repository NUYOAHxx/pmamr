"""Studio access to the same isolated point screening runs as the CLI."""
import json
from pathlib import Path
import tempfile
import threading
from types import SimpleNamespace
from typing import Literal
from uuid import uuid4

from fastapi import HTTPException
from pydantic import BaseModel, ConfigDict, Field

from vehicle_core.model import MODELS
from vehicle_core.nav_config import point_strategies
from . import mechanics
from .navigation_tuning import HEADING, decision, fields_for, run
from .point_matrix import SCENES
from .projects import Projects, VehicleProfile


class Screening(BaseModel):
    model_config = ConfigDict(extra='forbid')
    profile: VehicleProfile
    fields: list[str] = Field(min_length=1, max_length=8)
    joint: bool = Field(default=False, strict=True)
    robust: bool = Field(default=False, strict=True)
    repeat: int = Field(default=2, ge=1, le=3, strict=True)
    mode: Literal['strategy', 'direct'] = 'strategy'
    scene: Literal['site', 'fab'] = 'site'

    def inputs(self):
        p = self.profile
        if (p.model == 'original' or p.vehicle_source != 'design' or p.vendor or p.robot_plan or
                p.design_physics is not None or p.nav_tuning):
            raise ValueError('调参使用自研底盘与单点预设，不接受供应商模型、物理试验或项目参数覆盖')
        model = MODELS[p.model]
        strategy = next((s for s in point_strategies(model) if
                         (s['planner'], s['controller']) == (p.planner, p.controller)), None)
        if len(self.fields) != len(set(self.fields)) or (len(self.fields) > 1 and set(self.fields).intersection(HEADING)):
            raise ValueError('直道朝向单独对照，其他参数请勿重复选择')
        if self.joint and len(self.fields) != 2:
            raise ValueError('联合对照需要两个不同参数')
        if not strategy or set(self.fields) - set(fields_for(strategy, model)):
            raise ValueError('该组合没有启用所选调参项')
        if not all(50 <= d <= 5000 for d in p.size):
            raise ValueError('车身尺寸应在 50–5000 mm 之间')
        mechanics.selection(p.model, p.size, p.speed, p.structure, motion=p.motion)
        return strategy, p.model_dump(mode='json', include={'size', 'speed', 'structure', 'motion'})


class TuningLab:
    """Share the planar worker slot so tuning cannot starve a live preview."""
    def __init__(self, app, lab):
        self.lab = lab
        self.root = lab.root.parent / 'navigation-tuning'
        self.state = {'state': 'idle'}
        # The digest is independent of planar history. Never resume movement on restart.
        latest = self.root / 'latest.json'
        if latest.is_file() and not latest.is_symlink():
            try:
                saved = json.loads(latest.read_text())
                if (saved.get('state') in ('finished', 'cancelled', 'error') and
                        isinstance(saved.get('rows'), list) and saved.get('request', {}).get('fields')):
                    # Reports saved before scene selection ran on synthetic FAB.
                    saved['request'].setdefault('scene', (saved.get('summary') or {}).get('scene', 'fab'))
                    self.state = saved
            except (AttributeError, OSError, ValueError):
                pass
        self.worker = None
        self.cancel = threading.Event()
        self.catalog = {name: {s['planner'] + '/' + s['controller']: fields_for(s, model)
                               for s in point_strategies(model)} for name, model in MODELS.items()}
        app.get('/api/navigation-tuning')(self.get)
        app.post('/api/navigation-tuning')(self.start)
        app.post('/api/navigation-tuning/stop')(self.stop)

    def get(self):
        with self.lab.lock:
            return dict(self.state, catalog=self.catalog, heading=HEADING, rows=list(self.state.get('rows', ())))

    def start(self, request: Screening):
        strategy, vehicle = request.inputs()
        p = request.profile
        with self.lab.lock:
            if self.lab.thread and self.lab.thread.is_alive():
                raise HTTPException(409, '已有二维预演或自动调参在运行')
            out = self.root / uuid4().hex
            out.mkdir(parents=True, mode=0o700)
            args = SimpleNamespace(model=p.model, controller=p.controller, planner=p.planner,
                                   scene=request.scene, repeat=request.repeat, mode=request.mode, fields=request.fields,
                                   joint=request.joint, robust=request.robust, values=None, domain=87, out=out)
            self.state = dict(state='running', id=out.name, request=request.model_dump(mode='json'), rows=[])
            self.cancel.clear()
            self.lab.thread = threading.Thread(target=self.execute, args=(args, strategy, vehicle), daemon=True)
            self.lab.thread.start()
            return self.get()

    def stop(self):
        with self.lab.lock:
            if self.state['state'] == 'running':
                self.state['state'] = 'stopping'
                self.cancel.set()
                if self.worker and self.worker.poll() is None:
                    self.worker.stdin.close()
            return self.get()

    def attach(self, worker):
        with self.lab.lock:
            self.worker = worker
            if self.cancel.is_set():
                worker.stdin.close()

    def progress(self, row):
        with self.lab.lock:
            if self.cancel.is_set():
                raise InterruptedError('调参已停止')
            if 'eligible' not in row:
                self.state['current'] = row
                return
            self.worker = None
            record = {k: row.get(k) for k in ('stage', 'candidate', 'scene', 'site', 'repeat', 'changes',
                       'eligible', 'observed', 'navigation', 'final', 'elapsed_s', 'precision_s', 'stress', 'drive_response',
                       'intervention_s', 'failures', 'aisle')}
            self.state['rows'].append(record)

    def execute(self, args, strategy, vehicle):
        try:
            with tempfile.TemporaryDirectory() as tmp:
                store = Projects(Path(tmp), Path(tmp) / 'runs', [SCENES[args.scene]])
                summary = run(args, strategy, vehicle, store, progress=self.progress, on_worker=self.attach)
            summary['decision'], summary['regressions'] = decision(summary)
            (args.out / 'summary.json').write_text(json.dumps(summary, indent=2, allow_nan=False) + '\n')
            result = dict(state='finished', summary=summary)
        except Exception as exc:
            result = dict(state='error', error=str(exc))
        with self.lab.lock:
            self.worker = None
            self.state.pop('current', None)
            self.state.update(dict(state='cancelled') if self.cancel.is_set() else result)
            try:
                tmp = args.out / 'result.tmp'
                tmp.write_text(json.dumps(self.state, allow_nan=False))
                tmp.replace(self.root / 'latest.json')
            except (OSError, ValueError) as exc:
                self.state['error'] = f'未能保存调参摘要，{exc}'
