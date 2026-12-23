"""Studio's standalone reference-chassis lab, separate from the production queue."""
import json
import os
from pathlib import Path
import subprocess
import threading
from typing import Literal
from uuid import uuid4

from fastapi import HTTPException
from pydantic import BaseModel, ConfigDict, Field

from tools.planar_field import FIELDS
from tools.planar_matrix import candidate, result
from vehicle_core.nav_config import tuning

ROOT = Path(__file__).resolve().parents[1]


class Trial(BaseModel):
    model_config = ConfigDict(extra='forbid', strict=True, allow_inf_nan=False)
    model: Literal['differential','orthogonal_omni','mecanum','dual_steer','carter']
    planner: Literal['navfn','smac']
    controller: Literal['dwb','mppi','rpp']
    scene: Literal['straight','corridor','detour','corner','all']
    repeat: int = Field(default=1, ge=1, le=10)
    precision: bool = True
    use_candidate: bool = False
    low_rtf: bool = False
    overrides: dict[str, int | float] = Field(default_factory=dict, max_length=100)
    tolerance_mm: Literal[10,20,30,50,75,100] = 50

    def options(self):
        if self.controller == 'rpp' and self.model not in ('differential','carter'):
            raise ValueError('全向底盘不支持 RPP')
        if self.use_candidate:
            return candidate(self.planner,self.controller,self.model,self.tolerance_mm/1000)
        return tuning({'nav_tuning':dict(self.overrides, goal_xy_m=self.tolerance_mm/1000, goal_stopped=1)})


def command(spec, scene):
    args = ['-m','tools.planar_worker','--scene',scene,'--planner',spec.planner,'--controller',spec.controller,
            '--model',spec.model,'--hold','.5','--tuning',json.dumps(spec.options())]
    if spec.precision:
        args.append('--precision')
    if spec.low_rtf and not spec.use_candidate:
        args.append('--low-rtf')
    container = os.getenv('MRP_PLANAR_CONTAINER')
    if container:
        return ['docker','exec','-i','-w',os.getenv('MRP_PLANAR_ROOT','/check'),'-e','ROS_DOMAIN_ID=87',container,
                'bash','-c','source /opt/ros/jazzy/setup.bash && exec python3 "$@"','planar',*args]
    return [os.environ.get('MRP_PLANAR_PYTHON','/usr/bin/python3'), *args]


class Lab:
    def __init__(self, home):
        self.root = home/'planar'
        self.lock = threading.RLock()
        self.thread = self.proc = None
        self.cancel = threading.Event()
        self.status = {'state':'idle'}

    def get(self):
        with self.lock:
            return dict(self.status)

    def start(self, spec):
        spec.options()
        with self.lock:
            if self.thread and self.thread.is_alive():
                raise HTTPException(409,'已有二维试验在运行')
            folder = self.root/uuid4().hex
            folder.mkdir(parents=True, mode=0o700)
            scenes = (list(FIELDS) if spec.scene=='all' else [spec.scene])*spec.repeat
            self.status = dict(state='running', id=folder.name, spec=spec.model_dump(), planned=len(scenes), rows=[])
            self.cancel.clear()
            self.thread = threading.Thread(target=self.run, args=(spec, scenes, folder),daemon=True)
            self.thread.start()
            return self.get()

    def stop(self):
        with self.lock:
            if self.status['state']=='running':
                self.cancel.set()
                self.status['state']='stopping'
                if self.proc:
                    self.proc.stdin.close()
            return self.get()

    def close(self):
        self.stop()
        if self.thread:
            self.thread.join(6)

    def save(self, folder):
        tmp = folder/'summary.tmp'
        tmp.write_text(json.dumps({k:v for k,v in self.get().items() if k!='live'},allow_nan=False))
        tmp.replace(folder/'summary.json')

    def run(self, spec, scenes, folder):
        try:
            for i, scene in enumerate(scenes):
                path = folder/f'{i+1}-{scene}.json'
                with path.with_suffix('.log').open('x') as log:
                    with self.lock:
                        if self.cancel.is_set():
                            break
                        self.status.update(scene=scene,live=None)
                        self.proc = proc = subprocess.Popen(command(spec,scene),cwd=ROOT,text=True,
                            env=dict(os.environ, ROS_DOMAIN_ID='87'),stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=log)
                    try:
                        for line in proc.stdout:
                            if line.startswith('LIVE '):
                                with self.lock:
                                    self.status['live']=json.loads(line[5:])
                            elif line.startswith('TRACE '):
                                with path.open('x') as out:
                                    out.write(line[6:])
                    finally:
                        proc.stdin.close()
                        proc.stdout.close()
                        code = proc.wait(timeout=5)
                        with self.lock:
                            self.proc = None
                if self.cancel.is_set():
                    break
                if not path.exists():
                    raise ValueError('未取得轨迹，请检查 Jazzy、ROS 环境与试验目录：'+path.with_suffix('.log').read_text()[-360:])
                row = result(path,code,scene,spec.planner,spec.controller,spec.options(), model=spec.model, precision=spec.precision)
                if row.get('model') != spec.model or (spec.precision and row['passed'] and not row['precision'].get('passed')):
                    raise ValueError('底盘或精停证据不符，请同步二维工具版本')
                with self.lock:
                    self.status['rows']=[*self.status['rows'],row]
                self.save(folder)
            with self.lock:
                self.status['state']='cancelled' if self.cancel.is_set() else 'finished'
        except Exception as exc:
            with self.lock:
                self.status.update(state='error', error=str(exc))
        finally:
            self.save(folder)

    def trace(self, job: str, index: int):
        if len(job)!=32 or any(c not in '0123456789abcdef' for c in job) or not 0<=index<40:
            raise ValueError('无效试验编号')
        folder=self.root/job
        summary=folder/'summary.json'
        if folder.is_symlink() or summary.is_symlink() or not summary.is_file():
            raise ValueError('试验记录不存在')
        rows=json.loads(summary.read_text())['rows']
        if index>=len(rows) or rows[index]['scene'] not in FIELDS:
            raise ValueError('尚无轨迹')
        path=folder/f"{index+1}-{rows[index]['scene']}.json"
        if path.is_symlink() or not path.is_file():
            raise ValueError('轨迹不可用')
        return json.loads(path.read_text())

    def history(self):
        files=sorted(self.root.glob('*/summary.json'),key=lambda p:p.stat().st_mtime,reverse=True)
        return [json.loads(f.read_text()) for f in files[:10] if not f.is_symlink() and not f.parent.is_symlink()]


def mount(app, lab):
    app.get('/api/planar')(lab.get)
    app.get('/api/planar/trace/{job}/{index}')(lab.trace)
    app.get('/api/planar/history')(lab.history)
    app.post('/api/planar/stop')(lab.stop)

    @app.post('/api/planar')
    def start(spec: Trial):
        return lab.start(spec)
