"""Short lived, request-driven clearance probes. Never connect a keyboard to ROS."""
from dataclasses import replace
from math import hypot, isfinite
from threading import Lock
from time import monotonic
from uuid import uuid4

from pydantic import BaseModel, ConfigDict, Field

from vehicle_core.course import require
from vehicle_core.drive import Actuation, motion_step
from vehicle_core.model import Pose, Twist, load_model
from vehicle_core.workspace_plan import masked_cells
from .projects import Draft


class Keys(BaseModel):
    model_config = ConfigDict(extra='forbid', strict=True)
    sequence: int = Field(ge=1)
    forward: int = Field(default=0, ge=-1, le=1)
    turn: int = Field(default=0, ge=-1, le=1)
    side: int = Field(default=0, ge=-1, le=1)
    speed: float = Field(default=.35, ge=.01, le=1.)
    ticks: int = Field(default=1, ge=1, le=6)
    stop: bool = False
    reset: bool = False


class Probe:
    def __init__(self, store, draft, *, sampling_start=False):
        require(draft.mode == 'single' and (sampling_start or not draft.missing_start), '键盘试驾需要单车和已放置的起点')
        require(draft.vehicle_source == 'design' and not draft.design_physics, '键盘试驾仅支持运动学底盘')
        self.model = m = load_model(store.vehicle(draft))
        require(m.name != 'carter' and not m.design.mounted_navigation, '暂不支持外部标定资产或双扫描器')
        raw = store.source(draft.source)[1]
        from .usd_slice import coverage
        coverage(raw, m)
        require(not raw.get('parked') and not raw.get('height_profile'), '暂不支持停放车辆或动态高度图')
        self.margin = draft.static_clearance_m if draft.static_clearance_m is not None else raw['clearance_m']['static']
        require(all(map(isfinite, (*draft.start, self.margin))) and self.margin >= 0, '起点或净距无效')
        grid, _ = store.grid(draft.source, draft.layout, image=False)
        require(len(grid.data) <= 16_000_000, '试驾地图超过 1600 万格，请缩小制图范围')
        self.grid = replace(grid, data=masked_cells(grid, draft.keepouts)) if draft.keepouts else grid
        self.start = m.base(Pose(*draft.start))
        require(sampling_start or self.grid.footprint_free(Pose(*draft.start), m, self.margin), '起点与障碍、禁行区或边界冲突，请移动起点或检查车身尺寸')
        self.sequence = 0
        self.last = monotonic()
        self.reset()

    def reset(self):
        self.pose = self.start
        self.state = Actuation.stopped(self.model)
        self.distance = 0.

    def step(self, keys):
        require(keys.sequence == self.sequence + 1, '试驾指令顺序已改变，请重开试驾')
        m = self.model
        require(not keys.side or m.holonomic, '此底盘不支持横移')
        self.sequence = keys.sequence
        self.last = monotonic()
        blocked = ''
        if keys.reset:
            self.reset()
        elif keys.stop:
            self.state = self.state.lock()
        else:
            rate = keys.speed / max(1., hypot(keys.forward, keys.side))
            demand = Twist(keys.forward * (m.forward if keys.forward > 0 else m.reverse) * rate,
                           keys.turn * m.yaw_rate * keys.speed, keys.side * m.lateral * rate)
            for _ in range(keys.ticks):
                # Bound the entire swept footprint, including the offset axle during turns.
                # Refine tight manoeuvres so the extra swept allowance stays below 2 mm.
                left = 1/60
                while left > 1e-9:
                    dt = left
                    for _ in range(16):
                        pose, state, sweep = motion_step(m, self.pose, self.state, demand, dt)
                        if sweep <= .002:
                            break
                        dt *= .5
                    center = m.center(self.pose)
                    if sweep and not self.grid.footprint_free(center, m, self.margin+sweep):
                        self.state = self.state.lock()
                        blocked = '包络即将接触障碍或边界' if not self.grid.footprint_free(center, m, sweep) else '外扩净距不足'
                        break
                    new = m.center(pose)
                    self.distance += hypot(new.x-center.x, new.y-center.y)
                    self.pose, self.state = pose, state
                    left -= dt
                if blocked:
                    break
        return self.info(blocked)

    def info(self, blocked=''):
        p = self.model.center(self.pose)
        return dict(center=[p.x, p.y, p.yaw], twist=self.state.twist.vector, distance=self.distance,
                    clearance=self.margin, lateral=self.model.holonomic, blocked=blocked)


def mount(app, store):
    probes = {}
    lock = Lock()

    @app.post('/api/manual')
    def create(draft: Draft):
        probe = Probe(store, draft)
        key = uuid4().hex
        with lock:
            for k in list(probes):
                if monotonic()-probes[k].last > 300:
                    del probes[k]
            require(len(probes) < 8, '试驾窗口过多，请先退出其他试驾')
            probes[key] = probe
        return dict(probe.info(), key=key)

    @app.post('/api/manual/{key}')
    def drive(key: str, keys: Keys):
        with lock:
            if key in probes and monotonic() - probes[key].last > 300:
                del probes[key]
            require(key in probes, '试驾已过期，请重新进入')
            return probes[key].step(keys)

    @app.post('/api/manual/{key}/close')
    def close(key: str):
        with lock:
            probes.pop(key, None)
        return {'closed': True}
