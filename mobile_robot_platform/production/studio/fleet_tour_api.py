"""Local, draft-only fleet rehearsals sharing Studio's planar worker slot."""
import json
import os
import subprocess
from threading import Thread
from uuid import uuid4

from fastapi import HTTPException
from pydantic import BaseModel, ConfigDict, Field

from . import fleet_tour
from .planar import ROOT, Trial, command, project_leg
from .projects import SITE, Draft
from .rehearsal import project_key


class Start(BaseModel):
    model_config = ConfigDict(extra='forbid')
    draft: Draft
    key: str = Field(pattern='^[a-f0-9]{64}$')
    simulate_receipts: bool = Field(strict=True, default=False)


class Stop(BaseModel):
    model_config = ConfigDict(extra='forbid')
    id: str = Field(pattern='^[a-f0-9]{32}$')


def prepare(store, draft):
    path, raw = store.source(draft.source)
    if (path != SITE or raw.get('map_yaml') != '../maps/fab_map_true.yaml'
            or raw.get('map_pgm') != '../maps/fab_map_true.pgm'):
        raise ValueError('连续巡回仅支持 fab_map_true 现场地图')
    if draft.static_clearance_m not in (None, .1) or raw['clearance_m']['static'] != .1:
        raise ValueError('连续巡回要求静态净距 100 mm')
    tour = fleet_tour.Tour(store, draft)
    legs = fleet_tour.preview(tour)
    if tour.spare:
        fleet_tour.preview(tour, alternate=True)
    # Bind the preview to compiled inputs as well as the editable draft.
    key = project_key([tour.key, tour.world, list(tour.profiles.values())])
    return tour, {'key': key, 'legs': legs, 'simulated': tour.plan.supply}


class FleetTours:
    def __init__(self, app, lab, store):
        self.lab, self.store = lab, store
        self.root = lab.root.parent / 'fleet-tours'
        self.status = {'state': 'idle'}
        self.proc = None
        app.post('/api/fleet-tour/preview')(self.preview)
        app.post('/api/fleet-tour', status_code=202)(self.start)
        app.get('/api/fleet-tour')(self.get)
        app.post('/api/fleet-tour/stop')(self.stop)

    def preview(self, draft: Draft):
        return prepare(self.store, draft)[1]

    def busy(self):
        return bool(self.lab.thread and self.lab.thread.is_alive())

    def get(self):
        with self.lab.lock:
            return dict(self.status, busy=self.busy())

    def require_free(self):
        if self.busy():
            raise HTTPException(409, '已有二维预演、巡回或自动调参在运行')

    def start(self, request: Start):
        with self.lab.lock:
            self.require_free()
            previous = self.lab.thread
        plan = request.draft.fleet_plan
        if request.simulate_receipts != bool(plan and plan.supply):
            raise HTTPException(422, '双车补料须明确启用模拟回执，普通巡回不能模拟回执')
        tour, preview = prepare(self.store, request.draft)
        if preview['key'] != request.key:
            raise HTTPException(409, '巡回输入已变化，请重新预检')
        with self.lab.lock:
            self.require_free()
            if previous is not self.lab.thread:
                raise HTTPException(409, '预检期间已启动其他批次，请核对状态再发起')
            if self.root.is_symlink():
                raise ValueError('巡回目录不能是符号链接')
            self.root.mkdir(mode=0o700, exist_ok=True)
            job = uuid4().hex
            self.status = {
                'state': 'running', 'id': job, 'key': request.key, 'name': request.draft.name,
                'simulated': tour.plan.supply, 'planned': len(preview['legs']), 'rows': [], 'confirmations': [],
            }
            self.lab.thread = Thread(target=self.execute, args=(tour, self.root/job), daemon=True)
            self.lab.thread.start()
            return self.get()

    def stop(self, request: Stop):
        with self.lab.lock:
            if request.id != self.status.get('id'):
                raise HTTPException(409, '巡回批次已变化，未取消')
            self.close()
            return self.get()

    def close(self):
        with self.lab.lock:
            if self.status['state'] == 'running':
                self.status['state'] = 'stopping'
                if self.proc:
                    self.proc.stdin.close()  # planar_worker reaps its own node group on EOF

    def progress(self, event):
        # Publish immutable snapshots. A denied resume is an attempt, not a stop.
        kind = event['kind']
        with self.lab.lock:
            if kind == 'verified':
                cars = [{k: v[k] for k in ('robot', 'visit', 'precision')} for v in event['vehicles']]
                self.status['rows'] = [*self.status['rows'], {'leg': event['leg'], 'cars': cars}]
            elif kind == 'confirmation':
                self.status['confirmations'] = [*self.status['confirmations'], event['action']]
            elif kind in ('clear', 'recheck_clear'):
                self.status[kind] = event['source']
            elif kind == 'blocked':
                self.status['blocked'] = event['leg']
            elif kind == 'select_spare':
                self.status['retreat'] = event['target']['id']
            elif kind == 'failed':
                self.status['not_executed'] = [item['leg'] for item in event['not_executed']]

    def execute(self, tour, root):
        def dispatch(folder, project, domain):
            with self.lab.lock:
                self.status.update(leg=project['fleet_tour']['leg'], goals=[m['visit'] for m in project['members']])
            self.run_leg(folder, project, domain)

        try:
            domain = int(os.environ.get('MRP_FLEET_TOUR_DOMAIN', '86'))
            summary = fleet_tour.run_tour(tour, root, domain, worker=dispatch,
                                          simulated=tour.plan.supply, on_event=self.progress)
            if (summary['status'] != 'passed' or summary['draft_key'] != tour.key
                    or summary['legs'] != len(self.status['rows'])
                    or (tour.plan.supply and summary.get('receipt_source') != 'simulated')):
                raise ValueError('巡回结果与已复核记录不符')
            result = {'state': 'finished', 'events_sha256': summary['events_sha256']}
        except Exception as exc:  # noqa: BLE001 - always publish a terminal state from the worker thread
            result = {'state': 'error', 'error': str(exc) or type(exc).__name__}
        with self.lab.lock:
            self.proc = None
            self.status.update({'state': 'cancelled'} if self.status['state'] == 'stopping' else result)

    def run_leg(self, folder, project, domain):
        # Same packet and trace format as fleet_tour, with a cancellable stdin.
        settings = project['settings']
        spec = Trial(model=project['vehicle']['model'], scene='straight', **settings['navigation'],
                     overrides=settings['nav_tuning'], precision=True)
        packet = project_leg(project, project_key(project), 0)
        with (folder/'worker.log').open('x') as log:
            with self.lab.lock:
                if self.status['state'] != 'running':
                    raise InterruptedError('巡回已取消')
                proc = subprocess.Popen(
                    command(spec, 'project', domain=domain), cwd=ROOT, stdin=subprocess.PIPE,
                    stdout=subprocess.PIPE, stderr=log, text=True,
                    env=dict(os.environ, ROS_DOMAIN_ID=str(domain), PYTHONDONTWRITEBYTECODE='1'),
                )
            with proc:
                proc.stdin.write(json.dumps(packet, allow_nan=False)+'\n')
                proc.stdin.flush()
                with self.lab.lock:
                    self.proc = proc
                    if self.status['state'] == 'stopping':
                        proc.stdin.close()
                for line in proc.stdout:
                    if line.startswith('TRACE '):
                        with (folder/'fleet.json').open('x') as out:
                            out.write(line[6:])
                    elif not line.startswith(('LIVE ', 'GRID ')):
                        log.write(line)
            with (folder/'exit.txt').open('x') as out:
                out.write(str(proc.returncode))
            with self.lab.lock:
                self.proc = None
                if self.status['state'] == 'stopping':
                    raise InterruptedError('巡回已取消')
