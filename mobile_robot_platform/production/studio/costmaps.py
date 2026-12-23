"""Read a single bounded Nav2 preview under the local runs root."""
import base64
import json
import math
import re
import time
from contextlib import ExitStack
from pathlib import Path

from .history import _directory, _Run


def read_costmap(root, name, layer, member='', robot=''):
    if (not name or name.startswith('.') or Path(name).name != name or '\0' in name
            or layer not in ('local', 'global','scans')):
        raise ValueError('试验或图层无效')
    with ExitStack() as stack:
        def open_run(path, parent=None):
            return _Run(stack.enter_context(_directory(path, parent)), path.name, True)

        run = open_run(root / name)
        if run.has('mission.json') or run.has('batch.json'):
            if not member:
                return {'status': 'waiting'}
            if run.has('mission.json'):
                rows = run.data('mission.json')['rounds']
                pattern = r'leg[0-9]{4}'
            else:
                rows = run.data('batch.json', list)
                pattern = r'r[0-9]{5}'
            if not re.fullmatch(pattern, member) or not any(row.get('run') == member for row in rows):
                raise ValueError('试验成员无效')
            run = open_run(Path(member), run.fd)
        elif member and member != name:
            raise ValueError('试验成员无效')
        if run.has('fleet.json'):
            if not robot:
                return {'status': 'waiting'}
            if not re.fullmatch('[a-z][a-z0-9_]*', robot) or robot not in run.data('fleet.json'):
                raise ValueError('车辆无效')
            run = open_run(Path(robot), run.fd)
        if not run.has('case.json'):
            return {'status': 'unsupported'}
        case = run.data('case.json')
        namespace = case['robot']
        if layer=='scans' and not case.get('vehicle',{}).get('design',{}).get('mounted_navigation'):
            return {'status':'unsupported'}
        if robot and robot != namespace:
            raise ValueError('车辆命名空间不匹配')
        filename = f'costmap_{layer}.json'
        if not run.has(filename):
            return {'status': 'waiting'}
        grid = json.loads(run.read(filename, 200_000))
        if layer=='scans':
            from vehicle_core.model import recorded_model
            from vehicle_core.mounted_navigation import sources
            from vehicle_core.perception import SCAN_COUNT, SCAN_RANGE_MIN, SCAN_RANGE_MAX
            model = recorded_model(case)
            geometry = sources(model,case)
            if not (isinstance(grid,dict) and grid.get('robot')==namespace and
                    type(grid.get('stamp_ns')) is int and grid['stamp_ns']>0 and
                    type(grid.get('received')) in (int,float) and math.isfinite(grid['received']) and
                    isinstance(grid.get('scans'),dict) and grid['scans'].keys()==geometry.keys()):
                raise ValueError('双扫描器快照与试验不匹配')
            for ranges in grid['scans'].values():
                if not (isinstance(ranges,list) and len(ranges)==SCAN_COUNT and all(v is None or
                        (type(v) in (int,float) and (v==-1 or SCAN_RANGE_MIN<=v<=SCAN_RANGE_MAX)) for v in ranges)):
                    raise ValueError('扫描点格式无效')
            age=time.time()-grid['received']
            stale=not 0<=age<=5 or run.has('ros_trial.json') or run.has('halt.json')
            return dict(status='stale' if stale else 'live',age=age,stamp_ns=grid['stamp_ns'],
                        footprint=model.footprint,scans=grid['scans'],geometry=geometry)
        if not isinstance(grid, dict) or set(grid) != {
            'width', 'height', 'step', 'cells', 'robot', 'received', 'stamp_ns', 'origin', 'resolution', 'frame'
        }:
            raise ValueError('代价地图格式无效')
        w, h, step = grid['width'], grid['height'], grid['step']
        origin = grid['origin']
        if not (all(type(n) is int and n > 0 for n in (w, h, step, grid['stamp_ns']))
                and w*h <= 16_777_216 and step == (max(w, h)+383)//384
                and grid['robot'] == namespace and isinstance(namespace, str) and len(namespace) <= 256
                and isinstance(grid['frame'], str) and len(grid['frame']) <= 256
                and isinstance(origin, list) and len(origin) == 3
                and all(type(n) in (int, float) and math.isfinite(n)
                        for n in [*origin, grid['resolution'], grid['received']])
                and grid['resolution'] > 0 and isinstance(grid['cells'], str)):
            raise ValueError('代价地图元数据无效')
        cells = base64.b64decode(grid['cells'], validate=True)
        if len(cells) != ((w+step-1)//step)*((h+step-1)//step) or max(cells.replace(b'\xff', b''), default=0) > 100:
            raise ValueError('代价地图栅格无效')
        age = time.time() - grid['received']
        stale = not 0 <= age <= 5 or run.has('ros_trial.json') or run.has('halt.json')
        return dict(grid, status='stale' if stale else 'live', age=age)
