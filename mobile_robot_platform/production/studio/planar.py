"""Studio's standalone reference-chassis lab, separate from the production queue."""
from functools import lru_cache
import json
import os
from pathlib import Path
import subprocess
import threading
from typing import Literal
from uuid import uuid4

from fastapi import HTTPException
from pydantic import BaseModel, ConfigDict, Field

from .projects import Draft
from .rehearsal import compile_project
from .planar_evidence import (blocked_final_turn, gate_destination_error, point_stop_comparison, project_verdict,
                              verify_fleet_motion, verify_fleet_ticks, verify_graceful,
                              verify_guard, verify_reservations, verify_start_pose)
from tools.planar_field import PROJECT_HOLD_S, FIELDS, trial_model, MOTION_FIELDS
from tools.planar_matrix import candidate, result
from vehicle_core.model import Pose, load_model
from vehicle_core.nav_config import GOAL_XY_M, tuning

ROOT = Path(__file__).resolve().parents[1]


class Trial(BaseModel):
    model_config = ConfigDict(extra='forbid', strict=True, allow_inf_nan=False)
    model: Literal['differential','orthogonal_omni','mecanum','dual_steer','carter']
    planner: Literal['navfn','smac','smac2d','lattice']
    controller: Literal['dwb','mppi','rpp','graceful','nmpc']
    scene: Literal['straight','corridor','detour','corner','all']
    repeat: int = Field(default=1, ge=1, le=10)
    precision: bool = False
    use_candidate: bool = False
    low_rtf: Literal[False] = False
    motion: dict[str, float] = Field(default_factory=dict, max_length=7)
    overrides: dict[str, int | float] = Field(default_factory=dict, max_length=100)
    tolerance_mm: Literal[10,20,30,50,75,100] | None = None

    def options(self):
        if self.controller == 'rpp' and self.model not in ('differential','carter'):
            raise ValueError('全向底盘不支持 RPP')
        if self.controller == 'graceful' and self.model == 'carter':
            raise ValueError('Graceful 不支持 Carter')
        if self.controller == 'nmpc' and self.model != 'dual_steer':
            raise ValueError('NMPC 仅支持双舵轮底盘')
        if self.use_candidate and (self.motion or self.overrides or self.low_rtf):
            raise ValueError('矩阵候选不能混用草稿运动或导航参数')
        trial_model(self.model, self.motion)
        if self.use_candidate:
            return candidate(self.planner,self.controller,self.model,(self.tolerance_mm or 50)/1000)
        if self.tolerance_mm is None:
            return tuning({'nav_tuning':self.overrides})
        return tuning({'nav_tuning':dict(self.overrides, goal_xy_m=self.tolerance_mm/1000, goal_stopped=1)})


class ProjectTrial(BaseModel):
    study: bool = False
    stress: bool = False
    draft: Draft
    key: str = Field(pattern='^[0-9a-f]{64}$')


def runtime_manifest(root=ROOT):
    """Bind each container launch to the worker sources in this checkout."""
    from hashlib import sha256
    files = sorted(path for folder in ('tools', 'vehicle_core')
                   for path in (root / folder).rglob('*.py') if '__pycache__' not in path.parts)
    return ''.join(f'{sha256(path.read_bytes()).hexdigest()}  {path.relative_to(root)}\n' for path in files)


CONTAINER_LAUNCH = '''
if ! printf '%s' "$1" | sha256sum --quiet --check -; then
    echo '预演运行文件与 Studio 不一致，已阻止启动 Nav2。请同步当前版本的 tools 和 vehicle_core 并核对 MRP_PLANAR_ROOT。' >&2
    exit 78
fi
shift
source /opt/ros/jazzy/setup.bash && { [ ! -f ros2_ws/install/setup.bash ] || source ros2_ws/install/setup.bash; } && exec python3 "$@"
'''


def command(spec, scene, *, domain=87):
    # Only explicit fixture overrides may replace arrival settings. Projects use the compiled draft.
    options = spec.overrides if scene == 'project' else spec.options()
    args = ['-m','tools.planar_worker','--scene',scene,'--planner',spec.planner,'--controller',spec.controller,
            '--model',spec.model,'--hold',str(PROJECT_HOLD_S),'--tuning',json.dumps(options)]
    if scene == 'project':
        args.append('--project-stdin')
    if spec.motion:
        args.extend(['--motion',json.dumps(spec.motion)])
    if spec.precision:
        args.append('--precision')
    container = os.getenv('MRP_PLANAR_CONTAINER')
    if container:
        return ['docker','exec','-i','-w',os.getenv('MRP_PLANAR_ROOT','/check'),'-e',f'ROS_DOMAIN_ID={domain}',container,
                'bash','-c',CONTAINER_LAUNCH,'planar',runtime_manifest(),*args]
    return [os.environ.get('MRP_PLANAR_PYTHON','/usr/bin/python3'), *args]


def project_leg(payload, key, i):
    packet = dict(payload, key=key, target=payload['stops'][i][1], station=payload['station_flags'][i])
    if payload['entries'] and payload['entries'][i]:
        packet['entry'] = payload['entries'][i]
        packet['depart'] = payload['continuous'] and i + 1 < len(payload['stops'])
        if packet['depart']:
            following = payload['entries'][i+1]
            label, target = payload['stops'][i+1]
            packet['next_stop'] = dict(index=i+1, label=label, center=following['gate'] if following else target)
    return packet


def advance_route(payload, packet, trace, precision):
    start = load_model(packet['vehicle']).base(Pose(*packet['start']))
    try:
        verify_start_pose(trace.get('start_base'), packet.get('base', [start.x, start.y, start.yaw]))
    except ValueError as exc:
        raise ValueError('连续任务起点与上一段停稳位姿不符') from exc
    if precision:
        end = trace['departure' if packet.get('depart') else 'precision']
        if packet.get('depart'):
            from tools.planar_project import check_departure_plan
            plan = trace.get('departure_plan')
            check_departure_plan(plan, packet, load_model(packet['vehicle']), end)
            payload['incoming_plan'] = plan
        else:
            payload.pop('incoming_plan', None)
        payload['base'] = end['final_base']
        if 'final_steers' in end:
            payload['start_steers'] = end['final_steers']
    else:
        payload.pop('incoming_plan', None)
        payload['base'] = trace['samples'][-1][1:4]
        payload.pop('start_steers', None)


def live_snapshot(previous, live):
    """Rebuild the current snapshot for new subscribers and clients that missed a frame."""
    if 'plan' in live and not live.get('members'):
        live['plan_version'] = (previous.get('plan_version')
                                if previous.get('plan') == live['plan'] else None) or uuid4().hex
    elif 'plan_revision' in live and previous.get('plan_revision') == live['plan_revision']:
        live.update(plan=previous['plan'], plan_version=previous['plan_version'])
    return live


def fleet_rows(path, code, payload, key):
    from vehicle_core.model import Pose, load_model
    packet = json.loads(path.read_text())
    if (packet.get('project_key') != key or not packet.get('clock_topic') or
            packet.get('vehicle_margin_m') != payload['settings']['clearance_m']['vehicle'] or
            len(packet.get('members', [])) != len(payload['members'])):
        raise ValueError('Fleet snapshot mismatch')
    verify_fleet_ticks(packet['members'])
    if payload.get('fleet_protocol') == 2:
        from .planar_evidence import verify_fleet_precision, verify_fleet_readback
        from tools.planar_routes import verify_routes
        for trace in packet['members']:
            if type(trace.get('peer_brakes')) is not int or trace['peer_brakes'] < 0:
                raise ValueError('缺少车队联合制动记录')
            parked = payload.get('fleet_tour') and payload['reservations'][trace['robot']].get('hold')
            verify_fleet_precision(trace, payload['precision_stop'] and not parked)
        verify_routes(packet['members'], payload)
    if 'reservations' in payload:
        verify_reservations(packet['members'], payload['reservations'])
    if len(packet['members']) > 1:
        verify_fleet_motion(packet['members'], [load_model(m['vehicle']) for m in payload['members']],
                            packet['vehicle_margin_m'])
    rows, namespaces = [], set()
    for i, (member, trace) in enumerate(zip(payload['members'],packet['members'], strict=True)):
        name = f'robot{i+1:02}'
        model = load_model(member['vehicle'])
        config = member['settings']
        namespace = trace.get('namespace')
        origin = model.base(Pose(*member['start']))
        verify_start_pose(trace.get('start_base'), [origin.x, origin.y, origin.yaw])
        if (not namespace or namespace in namespaces or trace.get('robot') != name
                or not member.get('navigation_identity') or trace.get('navigation_identity') != member['navigation_identity']
                or trace.get('station') is not False or trace.get('entry') is not None
                or trace.get('project_key') != key or trace.get('destination') != member['target']
                or trace.get('navigation_readback',{}).get('status') != 'matched'
                or trace.get('motion') != {k:getattr(model,k) for k in MOTION_FIELDS}
                or trace.get('low_rtf') != config['low_rtf'] or 'approach_path' in trace
                or (not member.get('precision_stop') and 'precision' in trace)
                or trace.get('disturbance') != payload['disturbance']
                or trace.get('static_clearance_m') != config['clearance_m']['static']):
            raise ValueError(f'{name}: fleet member mismatch')
        namespaces.add(namespace)
        if payload.get('fleet_protocol') == 2:
            verify_fleet_readback(trace, member, model)
        verify_guard(trace, member, model, not trace.get('failures'))
        if payload.get('fleet_tour') and payload['reservations'][name].get('hold'):
            from .fleet_tour import verify_parked
            verify_parked(trace, member, packet['members'])
            rows.append(dict(robot=name, parked=True, passed=None, failures=[]))
            continue
        dest = path.parent/f'{i+1}-project.json'
        with dest.open('x') as out:
            json.dump(trace, out, allow_nan=False)
        row = result(dest, 0, 'project', **config['navigation'], tuning=config['nav_tuning'], model=model.name,
                     precision=member.get('precision_stop', False))
        project_verdict(row, trace, payload | member, fleet=True)
        if row['passed']:
            if trace.get('precision', {}).get('smooth_approach'):
                from .planar_evidence import verify_smooth_approach
                verify_smooth_approach(trace['precision'], payload | member, model)
        if config['navigation']['controller'] == 'graceful':
            verify_graceful(trace, member, row['passed'])
            row['final_segment_sampled'] = trace.get('final_segment_sampled', False)
        row['readback_status'] = trace.get('navigation_readback', {}).get('status')
        row.update(robot=name, station=f'车 {i+1}', scan_stats=trace.get('scan_stats'), peer_beams=trace['peer_beams'],
                   traffic=trace.get('traffic', []), peer_brakes=trace.get('peer_brakes'),
                   routes=[{k:v for k,v in r.items() if k != 'path'} for r in trace.get('routes', [])])
        rows.append(row)
    if (code and not packet['failures']) or (packet['failures'] and all(r['passed'] for r in rows)):
        raise ValueError('Fleet execution did not complete')
    return rows


def _valid_job_id(job):
    return len(job) == 32 and all(c in '0123456789abcdef' for c in job)


def _read_summary(path):
    if path.parent.is_symlink() or path.is_symlink() or not path.is_file():
        raise ValueError('试验记录不存在')
    summary = json.loads(path.read_text())
    if not isinstance(summary, dict) or summary.get('id') != path.parent.name:
        raise ValueError('试验记录与批次编号不符')
    return summary


@lru_cache(maxsize=32)
def _history_item(path, revision):
    """Cache only selector metadata. A new atomic summary has a new revision."""
    summary = _read_summary(path)
    project = summary.get('project')
    spec = summary['spec']
    return dict(id=summary['id'], planned=summary['planned'], count=len(summary['rows']),
                model=spec['model'], controller=spec['controller'],
                project_key=project['key'] if project else None,
                fleet=bool(project and project.get('members')),
                disturbance=bool(project and project.get('disturbance')))


class Lab:
    def __init__(self, home):
        self.root = home/'planar'
        self.lock = threading.RLock()
        self.thread = self.proc = None
        self.tuning_lab = None
        self.cancel = threading.Event()
        self.grids = {}
        self.status = {'state':'idle'}

    def get(self):
        with self.lock:
            return dict(self.status)

    def start(self, spec, compiled=None):
        if compiled:
            summary, payload, model = compiled
            options = payload['settings']['nav_tuning']
        else:
            summary = payload = None
            options = spec.options()
            model = trial_model(spec.model, spec.motion)
        motion = {k: getattr(model, k) for k in MOTION_FIELDS}
        with self.lock:
            if self.thread and self.thread.is_alive():
                raise HTTPException(409,'已有二维试验在运行')
            folder = self.root/uuid4().hex
            folder.mkdir(parents=True, mode=0o700)
            scenes = (list(FIELDS) if spec.scene=='all' else [spec.scene])*spec.repeat
            if compiled:
                scenes = ['project']*(1 if payload.get('members') else len(summary['stops']))
                (folder/'project.json').write_text(json.dumps(payload,allow_nan=False))
            snapshot = spec.model_dump()
            snapshot['tolerance_mm'] = options.get('goal_xy_m', GOAL_XY_M) * 1000
            if compiled:
                snapshot.update(scene='project', tolerance_mm=summary['goal_mm'])
            self.status = dict(state='running', project=summary, id=folder.name, spec=snapshot, motion=motion, tuning=options, planned=len(payload['members']) if payload and 'members' in payload else len(scenes), rows=[])
            self.grids.clear()
            self.cancel.clear()
            self.thread = threading.Thread(target=self.run, args=(spec, scenes, folder, payload),daemon=True)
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
        if self.tuning_lab:
            self.tuning_lab.stop()
        self.stop()
        if self.thread:
            self.thread.join(6)

    def save(self, folder):
        tmp = folder/'summary.tmp'
        tmp.write_text(json.dumps({k:v for k,v in self.status.items() if k != 'live'},allow_nan=False))
        tmp.replace(folder/'summary.json')

    def run(self, spec, scenes, folder, payload):
        try:
            for i, scene in enumerate(scenes):
                # Mixed routes may include both point goals and docking stations.
                leg = spec
                if payload and 'members' not in payload:
                    automatic = payload['station_flags'][i] or bool(payload['entries'] and payload['entries'][i])
                    preference = payload.get('precision_stop')
                    docking = automatic if preference is None else bool(preference)
                    leg = spec.model_copy(update={'precision': docking})
                path = folder/('fleet.json' if payload and 'members' in payload else f'{i+1}-{scene}.json')
                with path.with_suffix('.log').open('x') as log:
                    with self.lock:
                        if self.cancel.is_set():
                            break
                        self.grids.clear()
                        self.status.update(scene=scene,live=None)
                        self.proc = proc = subprocess.Popen(command(leg, scene), cwd=ROOT,text=True,
                            env=dict(os.environ, ROS_DOMAIN_ID='87'),stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=log)
                    try:
                        if payload:
                            packet = project_leg(payload, self.status['project']['key'], i)
                            proc.stdin.write(json.dumps(packet,allow_nan=False)+'\n')
                            proc.stdin.flush()
                        for line in proc.stdout:
                            if line.startswith('LIVE '):
                                live = json.loads(line[5:])
                                with self.lock:
                                    previous = self.status.get('live') or {}
                                    live.update(job=self.status['id'], leg=i)
                                    self.status['live'] = live_snapshot(previous, live)
                            elif line.startswith('GRID '):
                                _, scope, data = line.split(' ', 2)
                                grid = json.loads(data)
                                with self.lock:
                                    self.grids[scope] = dict(grid, version=uuid4().hex)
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
                    log_text = path.with_suffix('.log').read_text().strip()
                    if 'nav2_graceful_controller' in log_text and ('not found' in log_text or 'does not exist' in log_text):
                        raise ValueError('Jazzy 运行环境缺少官方 Graceful 控制器，请安装 ros-jazzy-nav2-graceful-controller')
                    raise ValueError(f'未取得轨迹（进程退出码 {code}）\n{log_text[-1800:]}')
                if payload and 'members' in payload:
                    rows = fleet_rows(path, code, payload, self.status['project']['key'])
                    with self.lock:
                        self.status['rows'] = rows
                    break
                row = result(path,code,scene,spec.planner,spec.controller,self.status['tuning'], model=spec.model, precision=leg.precision)
                trace = json.loads(path.read_text())
                if payload:
                    row['readback_status'] = trace.get('navigation_readback', {}).get('status')
                    project_verdict(row, trace, packet)
                    if packet.get('entry'):
                        row['navigation_to_gate'] = True
                        row['destination_at_handoff'] = gate_destination_error(trace, packet, load_model(packet['vehicle']))
                    if not row['passed'] and (stop := point_stop_comparison(trace, packet, load_model(packet['vehicle']))):
                        row['point_stop_comparison'] = stop
                    if not row['passed'] and (turn := blocked_final_turn(trace, packet)):
                        row['blocked_final_turn'] = turn
                    if payload['settings'].get('planar_profile'):
                        row['final_segment_sampled'] = trace.get('final_segment_sampled', False)
                        row['navigation_readback'] = trace['navigation_readback']
                    row['scan_stats'] = trace.get('scan_stats')
                    row['station'] = payload['stops'][i][0]
                    if payload['continuous'] and row['platform_passed']:
                        advance_route(payload, packet, trace, leg.precision)
                if trace.get('motion') != self.status['motion']:
                    raise ValueError('实际底盘运动参数与批次不一致，请同步二维工具版本')
                if row.get('model') != spec.model or (leg.precision and row['passed'] and not row['precision'].get('passed')):
                    raise ValueError('底盘或精停证据不符，请同步二维工具版本')
                with self.lock:
                    self.status['rows']=[*self.status['rows'],row]
                self.save(folder)
                if payload and payload['continuous'] and not row['platform_passed']:
                    break
            with self.lock:
                self.status['state']='cancelled' if self.cancel.is_set() else 'finished'
        except Exception as exc:
            with self.lock:
                self.status.update(state='error', error=str(exc))
        finally:
            self.save(folder)

    def summary(self, job: str):
        if not _valid_job_id(job):
            raise ValueError('无效试验编号')
        return _read_summary(self.root/job/'summary.json')

    def trace(self, job: str, index: int):
        if not 0 <= index < 40:
            raise ValueError('无效试验编号')
        rows = self.summary(job)['rows']
        folder = self.root/job
        if index>=len(rows) or rows[index]['scene'] not in (*FIELDS,'project'):
            raise ValueError('尚无轨迹')
        path=folder/f"{index+1}-{rows[index]['scene']}.json"
        if path.is_symlink() or not path.is_file():
            raise ValueError('轨迹不可用')
        trace = json.loads(path.read_text())
        if rows[index].get('robot'):
            if not 2 <= len(rows) <= 4:
                raise ValueError('Invalid fleet trace count')
            members = []
            for i in range(len(rows)):
                peer = folder/f'{i+1}-project.json'
                if peer.is_symlink() or not peer.is_file():
                    raise ValueError('Fleet trajectory unavailable')
                members.append(json.loads(peer.read_text()))
            trace['members'] = members
        return trace

    def history(self, compact: bool = False):
        files = []
        for folder in self.root.glob('*'):
            if not _valid_job_id(folder.name) or folder.is_symlink():
                continue
            path = folder/'summary.json'
            if path.is_symlink() or not path.is_file():
                continue
            try:
                stat = path.stat()
            except FileNotFoundError:
                continue
            files.append(((stat.st_mtime_ns, stat.st_ino, stat.st_size, stat.st_ctime_ns), path))
        items = []
        for revision, path in sorted(files, reverse=True):
            try:
                items.append(_history_item(path, revision) if compact else _read_summary(path))
            except (FileNotFoundError, ValueError, TypeError, KeyError, AttributeError):
                # A broken record must not obscure other independent runs.
                continue
            if len(items) == 10:
                break
        return items


def mount(app, lab, store):
    from .tuning_lab import TuningLab
    lab.tuning_lab = TuningLab(app, lab)
    @app.post('/api/planar/preview')
    def preview(draft: Draft, stress: bool = False, study: bool = False):
        return compile_project(store, draft, stress=stress, study=study)[0]

    @app.post('/api/planar/project')
    def start_project(request: ProjectTrial):
        draft = request.draft
        compiled = compile_project(store, draft, stress=request.stress, study=request.study)
        if compiled[0]['key'] != request.key:
            raise HTTPException(409, '项目输入已变化，请刷新预演')
        data = compiled[1]
        for check in compiled[0].get('preflight', []):
            if check['status'] == 'error':
                raise HTTPException(422, check['message'])
        config = data['settings']
        automatic = bool(data['entries'] or any(data['station_flags']))
        preference = data.get('precision_stop')
        spec = Trial(model=compiled[2].name, **config['navigation'], scene='straight',
                     overrides=config['nav_tuning'],
                     precision=automatic if preference is None else preference)
        return lab.start(spec, compiled)

    app.get('/api/planar')(lab.get)
    @app.get('/api/planar/grid/{job}/{scope}')
    def planar_grid(job: str, scope: str, version: str = ''):
        with lab.lock:
            grid = lab.grids.get(scope) if lab.status.get('id') == job else None
            return {'unchanged': True} if grid and grid['version'] == version else {'grid': grid}

    @app.get('/api/planar/live')
    def planar_live(plan_version: str = ''):
        with lab.lock:
            response = {k: lab.status[k] for k in ('state', 'id', 'live', 'planned') if k in lab.status}
            live = response.get('live')
            if live and plan_version and live.get('plan_version') == plan_version:
                response['live'] = {k: v for k, v in live.items() if k != 'plan'}
            return response

    app.get('/api/planar/trace/{job}/{index}')(lab.trace)
    app.get('/api/planar/history')(lab.history)
    app.get('/api/planar/history/{job}')(lab.summary)
    app.post('/api/planar/stop')(lab.stop)

    @app.post('/api/planar')
    def start(spec: Trial):
        return lab.start(spec)
