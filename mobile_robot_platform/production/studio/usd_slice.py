"""Studio-owned 2D slice sources. No invented survey anchors or Isaac run inputs."""
import asyncio
from hashlib import sha256
from io import BytesIO
import json
import math
from pathlib import Path
import sys
import tempfile
from typing import Literal
from uuid import UUID, uuid4
from zipfile import ZipFile, ZIP_DEFLATED

from fastapi import HTTPException, Request
from fastapi.responses import Response
from pydantic import BaseModel, ConfigDict, Field, model_validator

from vehicle_core import course
from vehicle_core.course import require
from vehicle_core.model import MODELS, Pose, load_model
from .projects import Draft
from .point_goals import sample_pose
from .usd_library import communicate_usd


class Slice(BaseModel):
    model_config = ConfigDict(extra='forbid', allow_inf_nan=False)
    floor_m: float = Field(default=0., ge=-10000, le=10000)
    bottom_m: float = Field(default=.005, ge=.002, le=20)
    top_m: float = Field(default=1., ge=.01, le=50)
    grid_mm: Literal[10, 25, 50] = 25
    geometry: Literal['collision', 'combined'] = 'combined'
    bounds: tuple[float,float,float,float] | None = None

    @model_validator(mode='after')
    def valid(self):
        require(self.top_m > self.bottom_m, '切片上界须高于下界')
        if self.bounds:
            x,y,u,v = self.bounds
            require(x < u and y < v and max(map(abs,self.bounds)) <= 1e7, '请核对裁剪范围的最小、最大坐标')
        return self


def coverage(raw, model):
    if raw.get('mode') == 'slice':
        cfg = raw['slice']['config']
        require(cfg['top_m'] >= model.bottom_z + model.envelope_height and cfg['bottom_m'] <= .01,
                f'此切片未覆盖车辆高度，请按距地 5 mm 至至少 {math.ceil(1000*(model.bottom_z+model.envelope_height))} mm 重新制图')





def point_case(path, raw):
    if raw.get('mode') != 'slice':
        return course.load_case(path, raw, planar=True)
    files = course.map_assets(raw, path.parent)
    model = load_model(raw['vehicle'])
    coverage(raw, model)
    grid = course.load_grid(files['map_yaml'], files['map_image'])
    a,b = (Pose(*raw[k]) for k in ('start_center_map', 'goal_center_map'))
    require(math.hypot(a.x-b.x,a.y-b.y) > course.FINE_CAPTURE_M, '起终点过近，请设置独立导航段')
    for label,p in [('起点',a),('目标',b)]:
        require(abs(p.yaw) <= math.pi and grid.footprint_free(p,model,raw['clearance_m']['static']),
                label+'角度无效或车身外扩与障碍、未知区、地图边界相交')
    return course.Case(raw, files, grid, model)


def register(store, path):
    fingerprint = course.digest(path)
    key = 'slice-' + path.parent.name
    store.sources[key] = (path, fingerprint)
    return key


def publish_slice(store, folder):
    """Commit the completed directory and its registry entry together on the event loop."""
    final = folder.parent/uuid4().hex
    folder.rename(final)
    try:
        return register(store, final/'source.json')
    except Exception:
        final.rename(folder)
        raise


def prepare_map(source, folder):
    meta = json.loads((folder/'slice.json').read_text())
    grid = course.load_grid(folder/'map.yaml', folder/'map.png')
    a = b = None
    try:
        a = sample_pose(grid, MODELS['differential'], .1, 42)
        b = sample_pose(grid, MODELS['differential'], .1, 43, a)
    except ValueError:
        pass  # Allow export, even for diagnostic bands and very small ROIs.
    raw = dict(mode='slice', robot='robot01', vehicle={'model':'differential'}, map_source='site',
               usd=str(source), map_yaml='map.yaml', map_image='map.png', floor_z_m=meta['config']['floor_m'],
               map_from_world=[0,0,0], registration_anchors=[], coverage={}, slice=meta,
               navigation={'planner':'navfn','controller':'dwb'}, nav_tuning={},
               clearance_m={'static':.1,'vehicle':.05}, start_center_map=a or grid.origin, goal_center_map=b or grid.origin,
               missing_start=a is None, missing_goal=b is None,
               map_hashes={file:course.digest(folder/file) for file in ('map.yaml','map.png')})
    (folder/'source.json').write_text(json.dumps(raw,allow_nan=False))


def mount(app, store, approved, worker):
    # HTTP proxies can keep the upstream connection alive after a tab aborts fetch.
    pending = {}

    @app.post('/api/slices/{job}/cancel')
    async def cancel(job: UUID):
        event = pending.get(job)
        if event is not None:
            event.set()
        return {'pending': event is not None}

    @app.post('/api/usd/{key}/slice')
    async def create(key: str, config: Slice, request: Request, job: UUID | None = None):
        job = job or uuid4()
        require(job not in pending, '切片任务已存在')
        pending[job] = cancelled = asyncio.Event()
        try:
            return await convert(key, config, request, cancelled)
        finally:
            pending.pop(job, None)

    async def convert(key, config, request, cancelled):
        if key in approved:
            path = approved[key]
            require(path.resolve(strict=True) == path and path.is_file(), 'USD 路径已改变，请重新选择')
        else:
            course_path, raw = store.source(key)
            path = (course_path.parent/raw['usd']).resolve(strict=True)
        require(path.is_file() and path.suffix.lower() in ('.usd','.usda','.usdc','.usdz'), '请选择 USD 根文件')
        store.slices.mkdir(mode=0o700, exist_ok=True)
        async with worker:
            if cancelled.is_set() or await request.is_disconnected():
                raise HTTPException(499, '已取消切片')
            with tempfile.TemporaryDirectory(dir=store.slices, prefix='.draft-') as tmp:
                folder = Path(tmp)
                with (folder/'worker.log').open('w+b') as log:
                    proc = await asyncio.create_subprocess_exec(sys.executable,'-I','-B',
                            str(Path(__file__).with_name('usd_slice_worker.py')), str(path),tmp,
                            stdin=asyncio.subprocess.PIPE, stdout=asyncio.subprocess.DEVNULL, stderr=log)
                    try:
                        await communicate_usd(proc, config.model_dump_json().encode(), request, cancelled)
                    except TimeoutError as exc:
                        raise ValueError('切片超过 5 分钟，请使用碰撞几何或缩小地图范围') from exc
                    if proc.returncode:
                        log.seek(max(0, log.tell()-1000))
                        raise ValueError('切片失败 · '+log.read().decode(errors='replace').strip())
                if cancelled.is_set() or await request.is_disconnected():
                    raise HTTPException(499, '已取消切片')
                await asyncio.to_thread(prepare_map, path, folder)
                if await request.is_disconnected() or cancelled.is_set():
                    raise HTTPException(499, '已取消切片')
                # No await between the last check and the atomic publication.
                key = publish_slice(store, folder)
                return await asyncio.to_thread(store.template, key)

    @app.get('/api/slices/{key}/map.zip')
    def download(key: str):
        path, raw = store.source(key)
        require(raw['mode']=='slice' and path.parent.parent == store.slices, '未知切片')
        # Package exactly the bytes used by the preview. An old archive or a
        # separately edited slice.json must never replace the approved map.
        payload = BytesIO()
        with ZipFile(payload, 'w', compression=ZIP_DEFLATED) as archive:
            for name in ('map.yaml', 'map.png'):
                data = (path.parent/name).read_bytes()
                require(sha256(data).hexdigest() == raw['map_hashes'][name], '切片已变更，请重新制图')
                archive.writestr(name, data)
            archive.writestr('slice.json', json.dumps(raw['slice'], ensure_ascii=False, allow_nan=False))
        return Response(content=payload.getvalue(), media_type='application/zip',
                        headers={'Content-Disposition': f'attachment; filename="map-{key[-8:]}.zip"'})

    @app.post('/api/planar/random-goal')
    def random_goal(draft: Draft, seed: int, kind: Literal['any','open','near','behind','turn']='any',
                    random_start: bool=False, continuous: bool=False):
        from .manual import Probe
        probe = Probe(store, draft, sampling_start=random_start)
        from .point_goals import sample_pair
        return sample_pair(probe, seed, None if random_start else draft.start, kind, continuous=continuous)
