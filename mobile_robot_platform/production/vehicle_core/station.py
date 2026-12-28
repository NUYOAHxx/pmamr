"""Optional same-host dispatcher. Consume only explicitly queued local batches."""
import argparse
from pathlib import Path
import os
import subprocess
import time

from vehicle_core.batch import drive_series, prepare_batch, report
from vehicle_core.course import digest, prepare, read_json, require, verify_run, write_json


def fresh_run(previous, config=None):
    """Revalidate saved assets into a new sibling. Never patch a manifest."""
    previous = previous.resolve(strict=True)
    stem,sep,suffix = previous.name.rpartition('-v')
    stem = stem if stem and sep and suffix.isdigit() else previous.name
    for number in range(1,10000):
        target = previous.with_name(stem+f'-v{number}')
        if not target.exists():
            break
    else:
        raise ValueError('Choose a new base directory')
    if (previous/'batch.json').is_file():
        require(config and config.is_absolute() and config.is_file(),
                'Enter the original editable comparison JSON to re-prepare this batch')
        prepare_batch(config,target)
    else:
        require((previous/'case.json').is_file() and not (previous/'fleet.json').exists(),
                'Choose a single run or a comparison batch')
        verify_run(previous,verify_assets=False)
        source = previous/'case.json'
        settings = read_json(source)
        require('fleet' not in settings and 'comparison' not in settings,
                'Rebuild the parent fleet or batch, not a member')
        prepare(source,target,settings)
    return target


def inputs(root):
    for name,lock in [('mission.json','kit.lock'),('fleet.json','isaac.started'),
                      ('batch.json','kit.lock'),('manifest.json','isaac.started')]:
        if (root/name).is_file():
            return root/name,root/lock
    raise ValueError('No prepared run')


def request(root):
    source,lock = inputs(root)
    require(lock.exists() and not (root/'runner.lock').exists(),'run is not awaiting ROS')
    write_json(root/'ros.request',dict(input_sha256=digest(source)))


class Observer:
    """Own only the RViz process created by this service, independent of Nav2."""
    def __init__(self):
        self.process = self.key = None

    def show(self,folder):
        from ament_index_python.packages import get_package_share_directory
        from vehicle_core.visual import observer_profile
        from types import SimpleNamespace
        verify_run(folder,verify_assets=False)
        settings = read_json(folder/'case.json')
        name = settings['robot']
        case = SimpleNamespace(settings=settings,robot=name,frame=lambda suffix: name+'/'+suffix)
        path = Path(get_package_share_directory('mrp_bringup'))/'rviz'/'single_course.rviz'
        text = observer_profile(path.read_text(),case)
        key = case.robot,text
        if self.process and self.process.poll() is None and self.key==key:
            return
        self.close()
        config = folder/'observer.rviz'
        config.write_text(text)
        self.process = subprocess.Popen(['rviz2','-d',str(config),'--ros-args',
                         '-r','__ns:=/'+case.robot,'-r','__node:=observer','-p','use_sim_time:=true',
                         '-r','/tf:=tf','-r','/tf_static:=tf_static'])
        self.key = key

    def close(self):
        if self.process and self.process.poll() is None:
            self.process.terminate()
            try:
                self.process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait()
        self.process = self.key = None


def dispatch(root,observer):
    source,lock = inputs(root)
    batch = source.name=='batch.json'
    if source.name!='mission.json':
        (root/'runner.lock').touch(exist_ok=False)
    try:
        require(not (root/'halt.json').exists() and lock.exists(),'Kit not attached')
        require(read_json(root/'ros.request')==dict(input_sha256=digest(source)),'changed request')
        rviz = 'true' if observer else 'false'
        if source.name=='mission.json':
            from vehicle_core.mission import run
            if observer:
                observer.close()
            run(root,rviz)  # mission.run owns runner.lock and checks every round
            return
        if batch:
            drive_series(root,'false',observer)
        else:
            from evaluation.verify import evaluate
            from vehicle_core.batch import wait_for
            from vehicle_core.fleet import members
            fleet = source.name=='fleet.json'
            folders = [root/name for name in members(root)] if fleet else [root]
            if observer:
                if fleet:
                    observer.close()
                else:
                    observer.show(root)
            for folder in folders:
                wait_for(root,folder/'io.sock',300)
            code = subprocess.run(['ros2','launch','mrp_bringup','single_course.launch.py',
                                   'run:='+str(root),'rviz:='+(rviz if fleet else 'false')]).returncode
            for folder in folders:
                wait_for(root,folder/'isaac_result.json',60)
            result = evaluate(root)
            write_json(root/'evaluation.json',result)
            require(not code and (result.get('status')=='passed' if fleet else result.get('arrival')),
                    'run failed, inspect evidence')
    except (Exception,KeyboardInterrupt) as exc:
        if not (root/'halt.json').exists():
            write_json(root/'halt.json',dict(reason=str(exc) or 'interrupted'))
        raise
    finally:
        if batch:
            report(root)


def rviz_enabled(parent,default):
    """Studio may override --rviz for the next dispatch."""
    try:
        settings = read_json(parent/'.mrp-rviz.json')
    except (OSError,ValueError,RecursionError):
        return default
    if isinstance(settings,dict) and isinstance(settings.get('enabled'),bool):
        return settings['enabled']
    return default


def heartbeat(parent,rviz,stop):
    from ament_index_python.packages import get_packages_with_prefixes
    from vehicle_core.nav_config import CONTROLLER_PACKAGES,PLANNER_PACKAGES
    wanted = {'rviz2','mrp_bringup','nav2_bringup','nav2_collision_monitor',
              *CONTROLLER_PACKAGES.values(),*PLANNER_PACKAGES.values()}
    packages = sorted(wanted.intersection(get_packages_with_prefixes()))
    while not stop.is_set():
        write_json(parent/'.mrp-station.json',dict(time=time.time(),parent=str(parent),
            ros=os.environ.get('ROS_DISTRO'),packages=packages,session=os.environ.get('MRP_STATION_SESSION'),
            ros_domain_id=os.environ.get('ROS_DOMAIN_ID') or None,
            rviz=rviz_enabled(parent,rviz),rviz_control=True,
            display=bool(os.getenv('DISPLAY') or os.getenv('WAYLAND_DISPLAY'))))
        stop.wait(2)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--runs',type=Path,required=True)
    parser.add_argument('--rviz',choices=('true','false'),default='true')
    args = parser.parse_args()
    require(os.environ.get('ROS_DISTRO')=='jazzy','source Jazzy and the built workspace')
    parent = args.runs.resolve(strict=True)
    require(parent.is_dir(),'use a trusted shared directory')
    default = args.rviz=='true'
    observer = None

    def update_observer():
        # Only the dispatch thread may close RViz, between trials.
        nonlocal observer
        if rviz_enabled(parent,default):
            if observer is None:
                observer = Observer()
        elif observer is not None:
            observer.close()
            observer = None

    import threading
    stop = threading.Event()
    threading.Thread(target=heartbeat,args=(parent,default,stop),daemon=True).start()
    print('Waiting for Kit under',parent,flush=True)
    try:
        while True:
            for flag in sorted(parent.glob('*/ros.request')):
                root = flag.parent
                if (root.is_symlink() or flag.is_symlink() or (root/'runner.lock').exists()
                        or (root/'halt.json').exists() or (root/'ros_trial.started').exists()):
                    continue
                try:
                    update_observer()
                    dispatch(root,observer)
                    print('Finished',root,flush=True)
                except Exception as exc:
                    print(root,exc,flush=True)
            if observer is not None:
                update_observer()
            time.sleep(.25)
    finally:
        stop.set()
        if observer:
            observer.close()


if __name__=='__main__':
    main()
