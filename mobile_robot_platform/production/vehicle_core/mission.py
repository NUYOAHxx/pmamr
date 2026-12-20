"""Barrier-scheduled jobs. New tasks are admitted only at verified standstill."""
import argparse
from contextlib import contextmanager
import fcntl
import json
import re
from math import hypot
from pathlib import Path
import subprocess
from uuid import uuid4

from vehicle_core.course import asset, digest, prepare, read_json, require, vector, write_json, map_assets, load_grid, verify_run
from vehicle_core.fleet import prepare_fleet
from vehicle_core.model import Pose,load_model
from vehicle_core.traffic import overlap,validate_zones


def dispatch(robots,tasks,done,grid,gaps):
    require(1 <= len(robots) <= 9,'mission needs 1–9 robots')
    ids = [t['id'] for t in tasks]
    require(len(set(ids))==len(ids) and all(isinstance(i,str) and i for i in ids),'duplicate or empty job')
    known = set(ids)
    require(done <= known, 'unknown completed job')
    ready = []
    for task in tasks:
        require(type(task['priority']) is int and isinstance(task['eligible'],list) and task['eligible']
                and set(task['eligible'])<=robots.keys() and isinstance(task.get('after',[]),list)
                and set(task.get('after',[]))<=known and isinstance(task['resources'],list),'bad task')
        vector(task['goal_center_map'],3,'goal')
        if task['id'] not in done and set(task.get('after',[]))<=done:
            ready.append(task)
    # Reject a cycle even if some unrelated jobs could run first.
    pending = {t['id']: set(t.get('after', [])) - done for t in tasks if t['id'] not in done}
    children = {}
    for name, deps in pending.items():
        for dep in deps:
            children.setdefault(dep, []).append(name)
    available = [name for name, deps in pending.items() if not deps]
    while available:
        name = available.pop()
        del pending[name]
        for child in children.get(name, ()):
            pending[child].remove(name)
            if not pending[child]:
                available.append(child)
    require(not pending, 'cyclic mission dependencies')
    ready.sort(key=lambda job:(-job['priority'],job['id']))
    models = {name:load_model(row['vehicle']) for name,row in robots.items()}
    starts = {name:Pose(*row['start_center_map']) for name,row in robots.items()}
    # Augment the matching when an urgent job occupies the only suitable robot for another job.
    jobs, occupied = {}, {}
    def assign(job,seen):
        point = Pose(*job['goal_center_map'])
        options = []
        for name in job['eligible']:
            if name in seen:
                continue
            m = models[name]
            length = hypot(point.x-starts[name].x,point.y-starts[name].y)
            if length<=.2 or not grid.footprint_free(point,m,gaps['static']):
                continue
            target = m.envelope_pose(m.base(point))
            if any(k!=name and overlap(target,box,max(.03,gaps['vehicle'])) for k,box in occupied.items()):
                continue
            options.append((length/m.forward,name,target))
        for _,name,target in sorted(options,key=lambda o:(o[1] in jobs,o[0],o[1])):
            seen.add(name)
            former,box = jobs.get(name),occupied.get(name)
            jobs[name],occupied[name] = job,target
            if not former or assign(former,seen):
                return True
            jobs[name],occupied[name] = former,box
        return False
    for job in ready:
        assign(job,set())
        if len(jobs)==len(robots):
            break
    # Idle robots stay as obstacles. Defer goals occupying their parking places.
    while True:
        remove = [n for n,box in occupied.items() if any(
            overlap(box,models[k].envelope_pose(models[k].base(starts[k])),gaps['vehicle'])
            for k in robots.keys()-jobs.keys())]
        if not remove:
            break
        for n in remove:
            del occupied[n],jobs[n]
    if not jobs:
        # A high-priority goal can be under a parked robot. Try a different
        # ready job before declaring deadlock, keeping every other start occupied.
        for job in ready:
            goal = Pose(*job['goal_center_map'])
            for name in sorted(job['eligible'], key=lambda n: hypot(
                    goal.x-starts[n].x, goal.y-starts[n].y)/models[n].forward):
                model = models[name]
                box = model.envelope_pose(model.base(goal))
                if (hypot(goal.x-starts[name].x, goal.y-starts[name].y) > .2
                        and grid.footprint_free(goal, model, gaps['static'])
                        and not any(overlap(box, models[k].envelope_pose(models[k].base(starts[k])),
                                            gaps['vehicle']) for k in robots if k != name)):
                    return {name:job}
    require(jobs or len(done)==len(tasks),'no feasible assignment, check dependencies, parking or eligible robots')
    return jobs


def prepare_mission(config,root):
    data = read_json(config)
    data['course'] = str((config.parent/data['course']).resolve())
    require(data['tasks'],'mission requires at least one job')
    require(type(data.get('auto_zones',False)) is bool,'auto_zones must be boolean')
    data['robots'] = {r['robot']:r for r in _unique(data['robots'])}
    if 'shared_start' in data:
        for row in data['robots'].values():
            require('parking_center_map' in row and 'start_center_map' not in row,'shared start needs parking poses')
            row['start_center_map'] = data['shared_start']['center_map']
    data.update(done=[],rounds=[],received=[])
    root.mkdir(mode=0o700)
    (root/'inbox').mkdir()
    advance(root,data)


def _unique(rows):
    require(len({row['robot'] for row in rows})==len(rows),'duplicate robot')
    for row in rows:
        require(re.fullmatch('[a-z][a-z0-9_]*', row['robot']) and
                set(row) <= {'robot','vehicle','navigation','nav_tuning','native_sensors','start_center_map','parking_center_map'},
                'invalid mission robot or unexpected scene override')
    return rows


@contextmanager
def inbox_lock(root):
    # Serialize final inbox scan and completion with producers on the shared host mount.
    with (root/'inbox.lock').open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        yield


def advance(root,data):
    with inbox_lock(root):
        _advance(root,data)


def _advance(root,data):
    source = Path(data['course'])
    common = read_json(source)
    require(type(data.get('auto_zones',False)) is bool,'auto_zones must be boolean')
    files = map_assets(common,source.parent)
    assets = [source,(source.parent/common['usd']).resolve(),*files.values()]
    if 'height_profile' in common:
        assets.append(asset(source.parent,common['height_profile'],('.json',)))
    hashes = {str(p):digest(p) for p in assets}
    require(data.setdefault('assets',hashes)==hashes,'mission scene or map changed')
    grid = load_grid(files['map_yaml'],files.get('map_image',files.get('map_pgm')))
    for path in sorted((root/'inbox').glob('*.json')):
        if path.name not in data['received']:
            data['tasks'].extend(read_json(path)['tasks'])
            data['received'].append(path.name)
    robots = data['robots']
    validate_zones(data.get('zones',{}),{t['id']:t for t in data['tasks']})
    jobs = dispatch(robots,data['tasks'],set(data['done']),grid,common.get('clearance_m',dict(static=.01,vehicle=.01)))
    if not jobs:
        write_json(root/'mission.json',data)
        write_json(root/'complete.json',dict(done=data['done']))
        return
    folder = root/f"leg{len(data['rounds'])+1:04d}"
    for name,row in robots.items():
        if name not in jobs:
            common.setdefault('parked',[]).append(dict(robot=name,vehicle=row['vehicle'],center_map=row['start_center_map']))
    first_queue = not data['rounds'] and 'shared_start' in data
    if first_queue:
        require(len(jobs)==len(robots)>=2,'shared first round requires a task per vehicle')
    if len(jobs)==1:
        name = next(iter(jobs))
        robot = robots[name]
        common.update({k:robot[k] for k in ('robot','vehicle','navigation','nav_tuning','native_sensors','start_center_map')
                       if k in robot},goal_center_map=jobs[name]['goal_center_map'])
        if 'comparison' in jobs[name]:
            common['comparison'] = jobs[name]['comparison']
        prepare(source,folder,common)
    else:
        cfg = root/(folder.name+'.json')
        rows = [dict(robots[n]) for n in robots if n in jobs]
        extra = {}
        if 'auto_zones' in data:
            extra['auto_zones'] = data['auto_zones']
        if first_queue:
            extra['shared_start'] = data['shared_start']
            for row in rows:
                row.pop('start_center_map')
        write_json(cfg,dict(course=str(source),robots=rows,zones=data.get('zones',{}),**extra,
                            tasks=[dict(t,eligible=[n]) for n,t in jobs.items()],
                            pullouts={k:v for k,v in data.get('pullouts',{}).items() if k in jobs}))
        prepare_fleet(cfg,folder,common_settings=common)
    data['rounds'].append(dict(run=folder.name,jobs={n:j['id'] for n,j in jobs.items()},
                               starts={n:robots[n]['start_center_map'] for n in jobs}))
    write_json(root/'mission.json',data)
    write_json(folder/'ready.json',data['rounds'][-1])


def verify_leg(root, data):
    leg = data['rounds'][-1]
    require(leg['run'] == f"leg{len(data['rounds']):04d}", 'mission round out of sequence')
    folder = root/leg['run']
    require(read_json(folder/'ready.json') == leg, 'mission leg mismatch')
    tasks = {t['id']: t for t in data['tasks']}
    jobs = leg['jobs']
    require(jobs and len(set(jobs.values())) == len(jobs) and not set(jobs.values()).intersection(data['done']),
            'duplicate mission assignment')
    if len(jobs)>1:
        from vehicle_core.fleet import members
        require(members(folder) == sorted(jobs), 'mission fleet roster mismatch')
    else:
        require(not (folder/'fleet.json').exists(), 'unexpected mission fleet')
    cases = {}
    for name, job in jobs.items():
        require(name in data['robots'] and re.fullmatch('[a-z][a-z0-9_]*', name), 'unknown mission robot')
        path = folder/name if len(jobs)>1 else folder
        verify_run(path, verify_assets=False)
        case = read_json(path/'case.json')
        cases[name] = case
        task = tasks[job]
        if 'comparison' in task:
            require(case.get('comparison') == task['comparison'], 'mission station mismatch')
        require(case['robot'] == name and name in task['eligible'] and set(task.get('after',[])) <= set(data['done'])
                and case['goal_center_map'] == task['goal_center_map']
                and case['start_center_map'] == leg['starts'][name] == data['robots'][name]['start_center_map']
                and (len(jobs)==1 or case['fleet']['task']['id']==job), 'mission assignment or pose mismatch')
    if len(jobs)>1:
        manual = data.get('zones',{})
        zones = cases[next(iter(cases))]['fleet'].get('zones')
        require(isinstance(zones,dict) and all(zones.get(k)==v for k,v in manual.items()),
                'mission traffic zones mismatch')
        if data.get('auto_zones'):
            require((folder/'traffic.json').is_file() and
                    read_json(folder/'traffic.json').get('zones') == zones,
                    'mission traffic analysis mismatch')
        else:
            require(zones == manual, 'mission traffic zones mismatch')
    return folder


def finish(root,data,result):
    leg = data['rounds'][-1]
    require(result['status']=='passed','mission halted at failed or invalid leg')
    folder = verify_leg(root,data)
    # Evaluators return tuples for poses. JSON round trips those as arrays.
    saved = read_json(folder/'evaluation.json')
    require(saved == json.loads(json.dumps(result, allow_nan=False)), 'mission evaluation changed')
    arrivals = {}
    for name,task in leg['jobs'].items():
        proof = saved['robots'][name] if len(leg['jobs'])>1 else saved
        path = folder/name if len(leg['jobs'])>1 else folder
        require(proof['status']=='passed' and proof['case_sha256']==digest(path/'case.json'),
                'missing verified arrival or wrong vehicle')
        arrivals[name] = vector(proof['final_center_map'],3,'verified arrival')
    for name,task in leg['jobs'].items():
        data['robots'][name].pop('parking_center_map',None)
        data['robots'][name]['start_center_map'] = arrivals[name]
        data['done'].append(task)
    # Keep a compact per-visit summary for the Studio index. Full evidence stays in the leg.
    for name, task in leg['jobs'].items():
        proof = saved['robots'][name] if len(leg['jobs'])>1 else saved
        leg.setdefault('measurements', {})[task] = {
            key: proof[key] for key in ('position_error_mm', 'shortest_yaw_error_deg', 'sim_s') if key in proof
        }
    leg['evaluation_sha256'] = digest(root/leg['run']/'evaluation.json')
    advance(root,data)


def run(root,rviz):
    from vehicle_core.batch import wait_for
    from evaluation.verify import evaluate
    (root/'runner.lock').touch(exist_ok=False)
    try:
        while not (root/'complete.json').exists():
            data = read_json(root/'mission.json')
            leg = data['rounds'][-1]
            folder = verify_leg(root,data)
            for n in leg['jobs']:
                wait_for(root,(folder/n if len(leg['jobs'])>1 else folder)/'io.sock',300)
            require(not (root/'halt.json').exists(),'mission stopped')
            code = subprocess.run(['ros2','launch','mrp_bringup','single_course.launch.py',
                                   'run:='+str(folder),'rviz:='+rviz]).returncode
            for n in leg['jobs']:
                wait_for(root,(folder/n if len(leg['jobs'])>1 else folder)/'isaac_result.json',60)
            result = evaluate(folder)
            write_json(folder/'evaluation.json',result)
            require(not code and not (root/'halt.json').exists(),'launch failed or mission stopped')
            finish(root,data,result)
    except (Exception,KeyboardInterrupt) as exc:
        write_json(root/'halt.json',dict(reason=str(exc) or 'interrupted'))
        raise


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('command',choices=('prepare','enqueue','ros'))
    parser.add_argument('--config',type=Path)
    parser.add_argument('--root',type=Path,required=True)
    parser.add_argument('--rviz',choices=('true','false'),default='false')
    a = parser.parse_args()
    root = a.root.resolve()
    if a.command=='ros':
        run(root,a.rviz)
    elif not a.config:
        parser.error('missing --config')
    elif a.command=='prepare':
        prepare_mission(a.config,root)
    else:
        tasks = read_json(a.config)['tasks']
        require(isinstance(tasks,list) and tasks,'empty jobs')
        with inbox_lock(root):
            require(not any((root/k).exists() for k in ('complete.json','halt.json')),'mission closed')
            write_json(root/'inbox'/(uuid4().hex+'.json'),dict(tasks=tasks))


if __name__=='__main__':
    main()
