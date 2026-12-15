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


def request(root):
    batch = (root/'batch.json').is_file()
    source = root/('batch.json' if batch else 'manifest.json')
    lock = root/('kit.lock' if batch else 'isaac.started')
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
    batch = (root/'batch.json').is_file()
    with (root/'runner.lock').open('x'):
        try:
            source = root/('batch.json' if batch else 'manifest.json')
            lock = root/('kit.lock' if batch else 'isaac.started')
            require(not (root/'halt.json').exists() and lock.exists(),'Kit not attached')
            require(read_json(root/'ros.request')==dict(input_sha256=digest(source)),'changed request')
            if batch:
                drive_series(root,'false',observer)
            else:
                from evaluation.verify import evaluate
                from vehicle_core.batch import wait_for
                if observer:
                    observer.show(root)
                wait_for(root,root/'io.sock',300)
                code = subprocess.run(['ros2','launch','mrp_bringup','single_course.launch.py',
                                       'run:='+str(root),'rviz:=false']).returncode
                wait_for(root,root/'isaac_result.json',30)
                result = evaluate(root)
                write_json(root/'evaluation.json',result)
                require(not code and result.get('arrival'),'single run failed, inspect evidence')
        except (Exception,KeyboardInterrupt) as exc:
            if not (root/'halt.json').exists():
                write_json(root/'halt.json',dict(reason=str(exc) or 'interrupted'))
            raise
        finally:
            if batch:
                report(root)


def heartbeat(parent,rviz,stop):
    from ament_index_python.packages import get_packages_with_prefixes
    from vehicle_core.nav_config import CONTROLLER_PACKAGES,PLANNER_PACKAGES
    wanted = {'rviz2','mrp_bringup','nav2_bringup','nav2_collision_monitor',
              *CONTROLLER_PACKAGES.values(),*PLANNER_PACKAGES.values()}
    packages = sorted(wanted.intersection(get_packages_with_prefixes()))
    while not stop.is_set():
        write_json(parent/'.mrp-station.json',dict(time=time.time(),parent=str(parent),
            ros=os.environ.get('ROS_DISTRO'),packages=packages,rviz=rviz,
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
    observer = Observer() if args.rviz=='true' else None
    import threading
    stop = threading.Event()
    threading.Thread(target=heartbeat,args=(parent,observer is not None,stop),daemon=True).start()
    print('Waiting for Kit under',parent,flush=True)
    try:
        while True:
            for flag in sorted(parent.glob('*/ros.request')):
                root = flag.parent
                if (root.is_symlink() or flag.is_symlink() or (root/'runner.lock').exists()
                        or (root/'halt.json').exists() or (root/'ros_trial.started').exists()):
                    continue
                try:
                    dispatch(root,observer)
                    print('Finished',root,flush=True)
                except Exception as exc:
                    print(root,exc,flush=True)
            time.sleep(.25)
    finally:
        stop.set()
        if observer:
            observer.close()


if __name__=='__main__':
    main()
