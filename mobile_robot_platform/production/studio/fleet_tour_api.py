"""Local, draft-only fleet rehearsals sharing Studio's planar worker slot."""
import os
from threading import Thread
from uuid import uuid4

from fastapi import HTTPException
from pydantic import BaseModel, ConfigDict, Field

from vehicle_core import supply

from . import fleet_tour
from .planar import command
from .projects import SITE, Draft
from .rehearsal import project_key


class Start(BaseModel):
    model_config = ConfigDict(extra='forbid')
    draft: Draft
    key: str = Field(pattern='^[a-f0-9]{64}$')
    simulate_receipts: bool = Field(strict=True, default=False)
    restart_of: str | None = Field(pattern='^[a-f0-9]{32}$', default=None)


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
    alternate = fleet_tour.preview(tour, alternate=True) if tour.spare else []
    # Bind the preview to compiled inputs as well as the editable draft.
    contract = supply.RECEIPT_CONTRACT if tour.plan.supply else None
    key = project_key([tour.key, tour.world, list(tour.profiles.values()), legs, alternate, contract])
    return tour, dict(key=key, legs=legs, simulated=tour.plan.supply, automatic=tour.plan.auto,
                      receipt_contract=contract, formal_acceptance=False)


class FleetTours:
    def __init__(self, app, lab, store):
        self.lab, self.store = lab, store
        self.root = lab.root.parent / 'fleet-tours'
        self.status = {'state': 'idle'}
        self.control = None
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
        if request.simulate_receipts != bool(plan and plan.supply and plan.receipt_source == 'simulated'):
            raise HTTPException(422, '补料须选择模拟回执并明确确认，人工回执尚未接入本地二维预演')
        tour, preview = prepare(self.store, request.draft)
        if preview['key'] != request.key:
            raise HTTPException(409, '巡回输入已变化，请重新预检')
        with self.lab.lock:
            self.require_free()
            if previous is not self.lab.thread:
                raise HTTPException(409, '预检期间已启动其他批次，请核对状态再发起')
            if request.restart_of and (request.restart_of != self.status.get('id')
                    or request.key != self.status.get('key')
                    or self.status['state'] not in ('cancelled', 'error', 'finished')):
                raise HTTPException(409, '重启批次或配置已变化，请重新预检')
            if self.root.is_symlink():
                raise ValueError('巡回目录不能是符号链接')
            self.root.mkdir(mode=0o700, exist_ok=True)
            job = uuid4().hex
            self.control = fleet_tour.RunControl(self.lab.lock)
            self.status = {
                'state': 'running', 'id': job, 'key': request.key, 'name': request.draft.name,
                'restart_of': request.restart_of, 'automatic': tour.plan.auto, 'formal_acceptance': False,
                'receipt_contract': preview['receipt_contract'],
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
            if self.status['state'] == 'running' and self.control.cancel():
                self.status['state'] = 'stopping'

    def progress(self, event):
        # Publish immutable snapshots. A denied resume is an attempt, not a stop.
        kind = event['kind']
        with self.lab.lock:
            if kind == 'verified':
                self.status['rows'] = [*self.status['rows'], fleet_tour.round_result(event)]
            elif kind == 'confirmation':
                self.status['confirmations'] = [*self.status['confirmations'], event['action']]
            elif kind in ('clear', 'recheck_clear'):
                self.status[kind] = event['source']
            elif kind == 'blocked':
                self.status['blocked'] = event['leg']
            elif kind == 'select_spare':
                self.status['retreat'] = event['target']['id']
            elif kind in ('cancelled', 'failed'):
                self.status['not_executed'] = [item['leg'] for item in event['not_executed']]
                self.status['unverified'] = event['unverified']
            elif kind == 'complete':
                self.status['state'] = 'verifying'

    def execute(self, tour, root):
        def dispatch(folder, project, domain):
            with self.lab.lock:
                self.control.check()
                self.status.update(leg=project['fleet_tour']['leg'], goals=[m['visit'] for m in project['members']])
            self.run_leg(folder, project, domain)

        try:
            domain = int(os.environ.get('MRP_FLEET_TOUR_DOMAIN', '86'))
            summary = fleet_tour.run_tour(tour, root, domain, worker=dispatch,
                                          simulated=tour.plan.supply, on_event=self.progress, control=self.control)
            if (summary['status'] != 'passed' or summary['draft_key'] != tour.key
                    or summary.get('platform_passed') is not True
                    or summary['rounds'] != self.status['rows'] or summary['legs'] != len(self.status['rows'])
                    or summary != fleet_tour.verify_tour(self.store, root)
                    or (tour.plan.supply and summary.get('receipt_source') != 'simulated')):
                raise ValueError('巡回结果与已复核记录不符')
            result = {'state': 'finished', 'events_sha256': summary['events_sha256'], 'replayed': True,
                      'platform_passed': True}
        except Exception as exc:  # noqa: BLE001 - always publish a terminal state from the worker thread
            result = {'state': 'error', 'platform_passed': False, 'error': str(exc) or type(exc).__name__}
        with self.lab.lock:
            self.status.update({'state': 'cancelled', 'platform_passed': False}
                               if self.status['state'] == 'stopping' else result)

    def run_leg(self, folder, project, domain):
        fleet_tour._worker(folder, project, domain, control=self.control, make_command=command)
