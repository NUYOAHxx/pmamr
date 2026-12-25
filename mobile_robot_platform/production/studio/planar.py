"""Studio's standalone reference-chassis lab, separate from the production queue."""
import json
import math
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
from tools.planar_field import FIELDS, trial_model, MOTION_FIELDS
from tools.planar_matrix import candidate, result
from vehicle_core.model import Pose, load_model
from vehicle_core.nav_config import GOAL_XY_M, tuning, within_target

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
        if self.controller == 'graceful':
            raise ValueError('Graceful 仅供项目地图单车点到点预演')
        if self.controller == 'rpp' and self.model not in ('differential','carter'):
            raise ValueError('全向底盘不支持 RPP')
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


def command(spec, scene):
    # Only explicit fixture overrides may replace arrival settings. Projects use the compiled draft.
    options = spec.overrides if scene == 'project' else spec.options()
    args = ['-m','tools.planar_worker','--scene',scene,'--planner',spec.planner,'--controller',spec.controller,
            '--model',spec.model,'--hold','.5','--tuning',json.dumps(options)]
    if scene == 'project':
        args.append('--project-stdin')
    if spec.motion:
        args.extend(['--motion',json.dumps(spec.motion)])
    if spec.precision:
        args.append('--precision')
    container = os.getenv('MRP_PLANAR_CONTAINER')
    if container:
        return ['docker','exec','-i','-w',os.getenv('MRP_PLANAR_ROOT','/check'),'-e','ROS_DOMAIN_ID=87',container,
                'bash','-c','source /opt/ros/jazzy/setup.bash && { [ ! -f ros2_ws/install/setup.bash ] || source ros2_ws/install/setup.bash; } && exec python3 "$@"','planar',*args]
    return [os.environ.get('MRP_PLANAR_PYTHON','/usr/bin/python3'), *args]


def verify_graceful(trace, packet, passed):
    """Check the actual plugins and independently remeasure the stationary centre."""
    audit = trace.get('navigation_readback', {})
    observed = audit.get('observed', {})
    settings = packet['settings']
    from vehicle_core.nav_config import planner_parameters
    expected = planner_parameters(load_model(packet['vehicle']), settings.get('navigation', {'planner':'smac', 'controller':'graceful'}), settings['nav_tuning'])
    if (trace.get('planar_profile') != settings['planar_profile'] or audit.get('status') != 'matched'
            or observed.get('controller_server.FollowPath.plugin') != 'nav2_graceful_controller::GracefulController'
            or observed.get('planner_server.GridBased.plugin') != expected['plugin']
            or ('minimum_turning_radius' in expected and
                observed.get('planner_server.GridBased.minimum_turning_radius') != expected['minimum_turning_radius'])):
        raise ValueError('Graceful 预演参数与 Nav2 实际读回不符')
    if not passed:
        return
    model = load_model(packet['vehicle'])
    target = Pose(*packet['target'])
    samples = trace['samples']
    if (not samples or trace.get('native_target_passed') is not True or trace.get('clearance_failure')
            or trace.get('execution') != 'planner_controller' or 'precision' in trace):
        raise ValueError('缺少无补偿到位证据')
    def at_target(sample):
        _, x, y, yaw = sample[:4]
        centre = model.center(Pose(x, y, yaw))
        return within_target(math.hypot(centre.x-target.x, centre.y-target.y),
                             math.remainder(yaw-target.yaw, math.tau))

    # elapsed_s and samples share the timer origin. Do not let coasting rescue a miss.
    success = trace['elapsed_s']
    action = next((s for s in reversed(samples) if s[0] <= success), None)
    if (action is None or not at_target(action) or success-action[0] > .25
            or action[1:3] != [trace['at_success']['x'], trace['at_success']['y']]):
        raise ValueError('导航动作返回时车身中心或航向未达标')
    end = samples[-1][0]
    for sample in reversed(samples):
        stamp, _, _, _, v, w = sample[:6]
        if stamp < success or not 0 <= end - stamp <= .25 or v or w or sample[-1] or not at_target(sample):
            break
        end = stamp
        if samples[-1][0] - stamp >= .5:
            return
    raise ValueError('原始轨迹不能证明车身中心与朝向连续停稳 0.5 秒')


def verify_fleet_ticks(members):
    # Earlier arrivals finish recording first, but their clocks must be exact prefixes.
    timelines = [[sample[0] for sample in m['samples']] for m in members]
    longest = max(timelines, key=len)
    if (any(not t or t != longest[:len(t)] for t in timelines)
            or any(not a < b for a,b in zip(longest, longest[1:]))):
        raise ValueError('车队轨迹缺失或未按同一仿真时钟采样')


def verify_reservations(traces, plan):
    """Recheck hand-offs on the common clock, including partially failed batches."""
    from math import isfinite
    releases = {}
    for trace in traces:
        name = trace['robot']
        rule = plan[name]
        expected = (['clear'] if rule['bay'] else []) + ['start', 'arrived']
        events = trace['traffic']
        kinds = [e['event'] for e in events]
        arrived = trace['navigation_passed'] and not trace.get('failures')
        if (trace['reservation'] != rule or kinds != expected[:len(kinds)] or
                arrived != (kinds == expected)):
            raise ValueError(f'{name}: reservation sequence mismatch')
        last = 0.
        for event in events:
            stamp = event['seconds']
            if not isfinite(stamp) or stamp < last:
                raise ValueError(f'{name}: invalid reservation time')
            last = releases[name+':'+event['event']] = stamp
    for name, rule in plan.items():
        start = releases.get(name+':start')
        if start is not None and any(token not in releases or releases[token] > start for token in rule['after']):
            raise ValueError(f'{name}: started without corridor release')


def fleet_rows(path, code, payload, key):
    from vehicle_core.model import Pose, load_model
    packet = json.loads(path.read_text())
    if (packet.get('project_key') != key or not packet.get('clock_topic') or
            packet.get('vehicle_margin_m') != payload['settings']['clearance_m']['vehicle'] or
            len(packet.get('members', [])) != len(payload['members'])):
        raise ValueError('Fleet snapshot mismatch')
    verify_fleet_ticks(packet['members'])
    if 'reservations' in payload:
        verify_reservations(packet['members'], payload['reservations'])
    rows, namespaces = [], set()
    for i, (member, trace) in enumerate(zip(payload['members'],packet['members'], strict=True)):
        name = f'robot{i+1:02}'
        model = load_model(member['vehicle'])
        config = member['settings']
        namespace = trace.get('namespace')
        origin = model.base(Pose(*member['start']))
        if (not namespace or namespace in namespaces or trace.get('robot') != name
                or trace.get('start_base') != [origin.x, origin.y, origin.yaw]
                or trace.get('station') is not False or trace.get('entry') is not None
                or trace.get('project_key') != key or trace.get('destination') != member['target']
                or trace.get('navigation_readback',{}).get('status') != 'matched'
                or trace.get('motion') != {k:getattr(model,k) for k in MOTION_FIELDS}
                or trace.get('low_rtf') != config['low_rtf'] or 'precision' in trace
                or trace.get('disturbance') != payload['disturbance']
                or trace.get('static_clearance_m') != config['clearance_m']['static']):
            raise ValueError(f'{name}: fleet member mismatch')
        namespaces.add(namespace)
        dest = path.parent/f'{i+1}-project.json'
        with dest.open('x') as out:
            json.dump(trace, out, allow_nan=False)
        row = result(dest, 0, 'project', **config['navigation'], tuning=config['nav_tuning'], model=model.name)
        if config['navigation']['controller'] == 'graceful':
            verify_graceful(trace, member, row['passed'])
            row['final_segment_sampled'] = trace.get('final_segment_sampled', False)
        row['readback_status'] = trace.get('navigation_readback', {}).get('status')
        row.update(robot=name, station=f'车 {i+1}', scan_stats=trace.get('scan_stats'), peer_beams=trace['peer_beams'],
                   traffic=trace.get('traffic', []))
        rows.append(row)
    if (code and not packet['failures']) or (packet['failures'] and all(r['passed'] for r in rows)):
        raise ValueError('Fleet execution did not complete')
    return rows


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
        self.stop()
        if self.thread:
            self.thread.join(6)

    def save(self, folder):
        tmp = folder/'summary.tmp'
        tmp.write_text(json.dumps({k:v for k,v in self.get().items() if k!='live'},allow_nan=False))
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
                        self.status.update(scene=scene,live=None)
                        self.proc = proc = subprocess.Popen(command(leg, scene), cwd=ROOT,text=True,
                            env=dict(os.environ, ROS_DOMAIN_ID='87'),stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=log)
                    try:
                        if payload:
                            packet = dict(payload, key=self.status['project']['key'], target=payload['stops'][i][1],
                                          station=payload['station_flags'][i])
                            if payload['entries']:
                                packet['entry'] = payload['entries'][i]
                            proc.stdin.write(json.dumps(packet,allow_nan=False)+'\n')
                            proc.stdin.flush()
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
                    if payload['settings'].get('planar_profile'):
                        verify_graceful(trace, packet, row['passed'])
                        row['final_segment_sampled'] = trace.get('final_segment_sampled', False)
                        row['navigation_readback'] = trace['navigation_readback']
                    if trace.get('project_key') != self.status['project']['key']:
                        raise ValueError('Project snapshot mismatch')
                    if (trace.get('station') != packet['station'] or trace.get('entry') != packet.get('entry')
                            or trace.get('destination') != packet['target']):
                        raise ValueError('预演接管点或工位与当前任务不符，请同步二维工具')
                    if trace.get('static_clearance_m') != payload['settings']['clearance_m']['static']:
                        raise ValueError('预演未按项目静态净距检查，请同步二维工具')
                    if trace.get('disturbance') != payload['disturbance']:
                        raise ValueError('雷达压力测试设置与运行记录不一致')
                    row['scan_stats'] = trace.get('scan_stats')
                    row['station'] = payload['stops'][i][0]
                    if payload['continuous'] and row['passed']:
                        payload['base'] = (trace['precision']['final_base'] if leg.precision else trace['samples'][-1][1:4])
                if trace.get('motion') != self.status['motion']:
                    raise ValueError('实际底盘运动参数与批次不一致，请同步二维工具版本')
                if row.get('model') != spec.model or (leg.precision and row['passed'] and not row['precision'].get('passed')):
                    raise ValueError('底盘或精停证据不符，请同步二维工具版本')
                with self.lock:
                    self.status['rows']=[*self.status['rows'],row]
                self.save(folder)
                if payload and payload['continuous'] and not row['passed']:
                    break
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

    def history(self):
        files=sorted(self.root.glob('*/summary.json'),key=lambda p:p.stat().st_mtime,reverse=True)
        return [json.loads(f.read_text()) for f in files[:10] if not f.is_symlink() and not f.parent.is_symlink()]


def mount(app, lab, store):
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
        config = data['settings']
        automatic = bool(data['entries'] or any(data['station_flags']))
        preference = data.get('precision_stop')
        spec = Trial(model=compiled[2].name, **config['navigation'], scene='straight',
                     overrides=config['nav_tuning'],
                     precision=automatic if preference is None else preference)
        return lab.start(spec, compiled)

    app.get('/api/planar')(lab.get)
    app.get('/api/planar/trace/{job}/{index}')(lab.trace)
    app.get('/api/planar/history')(lab.history)
    app.post('/api/planar/stop')(lab.stop)

    @app.post('/api/planar')
    def start(spec: Trial):
        return lab.start(spec)
