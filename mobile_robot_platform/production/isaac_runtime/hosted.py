"""Lifecycle for one run owned by an existing Kit application. No Kit imports on test hosts."""
from contextlib import ExitStack
from pathlib import Path
import time

from isaac_runtime.run import Channel, CourseLoop, run_inputs, save_results
from vehicle_core.course import feedback_timeout, require, write_json
from vehicle_core.perception import SCAN_PERIOD_STEPS
from vehicle_core.protocol import NANO


class HostedRun:
    def __init__(self, host):
        self.host = host
        self.stack = ExitStack()
        self.channels = {}
        self.sensors = []
        self.loop = self.folders = self.last_wall = self.last_stamp = None
        self.fault = None
        self.isolated_failure = None
        self.closed = False
        self.steps = 0

    def arm(self, folder):
        require(not self.closed and not self.folders, 'run already armed')
        root = Path(folder).expanduser().resolve(strict=True)
        cases, folders = run_inputs(root)
        first, *others = cases.values()
        self.feedback_timeout = min(map(feedback_timeout, cases.values()))
        self.host.check_stage(first.assets['usd'])
        with (root / 'isaac.started').open('x'):
            self.folders = folders
        self.host.attach(self.stack)
        with self.host.edit():
            self.scene = self.host.create_scene(first, others)
        self.stack.callback(self.scene.stage_notice.Revoke)
        for name,case in cases.items():
            if 'native_sensors' in case.settings:
                from isaac_runtime.sensors import Recorder
                vehicle = self.scene.vehicles[name]
                self.scene.creating_products = True
                try:
                    with self.host.edit():
                        sensor = Recorder(self.host.stage,vehicle.robot_path,vehicle.model,
                                          case.settings['native_sensors'],folders[name],self.stack)
                finally:
                    self.scene.creating_products = False
                self.sensors.append(sensor)
                self.scene.render_paths.extend(sensor.paths)
        self.host.subscribe(self.stack, self.physics)

    def physics(self, dt):
        # Do not unsubscribe, destroy USD prims or wait for sockets inside PhysX.
        if self.closed or self.fault or (self.loop and self.loop.deadline is not None):
            return
        try:
            self.host.check_active()
            require(0 < dt and dt*SCAN_PERIOD_STEPS <= .2 + 1e-7,
                    'host physics step cannot meet the 0.2 s scan deadline')
            stamp = round(self.host.sim_seconds() * NANO)
            wall = time.monotonic()
            require(stamp >= 0 and (self.last_stamp is None or
                    abs(stamp-self.last_stamp-round(dt*NANO)) <= 1000),
                    'host physics clock skipped, repeated or reversed')
            require(self.last_wall is None or wall-self.last_wall <= self.feedback_timeout,
                    'host physics feedback stalled')
            self.last_stamp, self.last_wall = stamp, wall
            self.steps += 1
            if self.steps < 3:
                return
            if self.loop is None:
                try:
                    self.scene.verify_physics()
                except Exception as exc:
                    self.fail(f'{type(exc).__name__}: {exc}')
                    for name, vehicle in self.scene.vehicles.items():
                        try:
                            write_json(self.folders[name] / 'isaac_preflight_failure.json', {
                                'coverage_ok': False, 'reason': self.fault, 'robot': name,
                                'version': self.host.version, 'stamp_ns': stamp,
                                'colliders': getattr(vehicle, 'collisions', None),
                                'probes': getattr(vehicle, 'probe_evidence', []),
                                'dependencies_sha256': getattr(vehicle, 'dependencies', {}),
                            })
                        except Exception as error:
                            self.fault += f' · {name} 预检取证失败: {error}'
                    return
                for name, vehicle in self.scene.vehicles.items():
                    vehicle.preflight['runtime'] = 'full_kit_extension'
                    vehicle.preflight['physics_dt_s'] = float(dt)
                    self.channels[name] = Channel(self.stack, vehicle, self.folders[name], self.host.version)
                self.loop = CourseLoop(self.scene, self.channels)
                self.last_wall = time.monotonic()
            with self.host.edit():
                self.loop.tick(stamp, self.last_wall)
        except Exception as exc:
            if len(self.channels)==1 and self.loop and not getattr(self.scene,'changed_environment',None):
                ch = next(iter(self.channels.values()))
                if 'comparison' in self.scene.case.settings and 'fleet' not in self.scene.case.settings:
                    if getattr(ch,'blocked',None) and ch.blocked['phase'] in ('nav','nav_stop','fine','insert','settle','exit','turn','depart'):
                        self.isolated_failure = 'blocked'
                    elif getattr(ch.control,'target_failure',None):
                        self.isolated_failure = ch.control.target_failure
            self.fail(f'{type(exc).__name__}: {exc}')

    def fail(self, reason):
        if not self.fault:
            self.fault = reason
            for channel in self.channels.values():
                channel.control.stop(reason)
                if getattr(channel,'physical',None):
                    try:
                        with self.host.edit():
                            channel.physical.stop()
                    except Exception as exc:
                        self.fault += f' · 关节停轮失败 {exc}'

    def update(self):
        if self.closed:
            return
        try:
            wall = time.monotonic()
            if self.fault:
                self.close()
            elif self.loop and self.loop.deadline is not None:
                if self.loop.drained(wall):
                    self.close()
            else:
                self.host.check_active()
                if self.steps:
                    require(self.host.playing(), 'timeline stopped or paused during trial')
                    require(wall-self.last_wall <= self.feedback_timeout, 'host physics feedback stalled')
                    if any(c.control.phase in ('nav','fine','insert','settle','exit','turn','depart') for c in self.channels.values()):
                        for sensor in self.sensors:
                            sensor.capture(self.last_stamp/NANO)
        except Exception as exc:
            self.close(f'{type(exc).__name__}: {exc}')

    def close(self, reason=None):
        if self.closed:
            return
        self.closed = True
        try:
            if reason:
                self.isolated_failure = None
                self.fail(reason)
        except Exception as exc:
            # fail() must never skip stack.close() below, or aborted vehicles
            # stay composed on the session layer and block the next mount.
            self.fault = self.fault or f'cleanup during fail: {exc}'
        for sensor in self.sensors:
            try:
                sensor.finish()
            except Exception as exc:
                self.isolated_failure = None
                self.fail(str(exc))
        try:
            self.stack.close()
        except Exception as exc:
            self.isolated_failure = None
            self.fail(f'extension cleanup failed: {exc}')
        if self.isolated_failure:
            ch = next(iter(self.channels.values()))
            ch.actual = ch.actual.lock()
            ch.isolated_failure = self.isolated_failure
        if self.folders:
            save_results(self.folders, self.channels, self.fault)


class HostedBatch:
    """One stage and one Play operation. Never overlap ROS launch lifetimes."""
    def __init__(self, host, root):
        from vehicle_core.batch import roster
        self.host, self.root = host, root
        self.rows = roster(root)
        self.current = self.folder = self.fault = self.deadline = None
        self.closed = False
        self.poll_at = 0.
        self.pause_requested = False

    @property
    def channels(self):
        return self.current.channels if self.current else {}

    def start_next(self):
        from vehicle_core.batch import next_trial
        self.folder = next_trial(self.root, self.rows)
        if self.folder is None:
            self.closed = True
            return
        self.current = HostedRun(self.host)
        self.current.arm(self.folder)

    def can_advance(self):
        return (self.folder/'evaluated.json').is_file()

    def update(self):
        if self.closed:
            return
        now = time.monotonic()
        if now >= self.poll_at:
            self.poll_at = now+.2
            if (self.root/'halt.json').exists():
                self.close('batch halted by ROS runner')
                return
            if self.current is None:
                if not self.host.playing() or now > self.deadline:
                    self.close('timeline paused or evaluation timed out between runs')
                elif self.can_advance():
                    if type(self) is HostedBatch and self.pause_requested:
                        from vehicle_core.batch import next_trial
                        if (self.root/'paused').exists() or next_trial(self.root,self.rows):
                            (self.root/'paused').touch()
                            self.deadline = now+180
                            return
                    (self.root/'paused').unlink(missing_ok=True)
                    self.start_next()
        if self.current:
            self.current.update()
            if self.current.closed:
                if self.current.fault and not (type(self) is HostedBatch and
                                               self.current.isolated_failure):
                    self.close(self.current.fault)
                else:
                    self.current = None
                    self.deadline = now+180

    def close(self, reason=None):
        if self.closed:
            return
        self.closed, self.fault = True, reason
        (self.root/'paused').unlink(missing_ok=True)
        if self.current:
            self.current.close(reason)
        if reason and not (self.root/'halt.json').exists():
            from vehicle_core.course import write_json
            write_json(self.root/'halt.json', dict(reason=reason))


class HostedMission(HostedBatch):
    def __init__(self, host, root):
        self.host,self.root,self.index = host,root,0
        self.current = self.folder = self.fault = self.deadline = None
        self.closed = False
        self.poll_at = 0.

    def can_advance(self):
        return (self.root/'complete.json').exists() or (self.root/f'leg{self.index+1:04d}'/'ready.json').is_file()

    def start_next(self):
        from vehicle_core.course import read_json,digest
        state = read_json(self.root/'mission.json')
        if self.index:
            past = state['rounds'][self.index-1]
            proof = self.folder/'evaluation.json'
            require(past['evaluation_sha256']==digest(proof) and read_json(proof)['status']=='passed',
                    'unverified mission handoff')
            result = read_json(proof)
            for name in past['jobs']:
                arrival = result['robots'][name] if len(past['jobs'])>1 else result
                require(state['robots'][name]['start_center_map'] == arrival['final_center_map'],
                        'mission start differs from measured arrival')
        if (self.root/'complete.json').exists():
            require(len(state['done'])==len(state['tasks']),'incomplete mission')
            self.closed = True
            return
        self.index += 1
        self.folder = self.root/f'leg{self.index:04d}'
        from vehicle_core.mission import verify_leg
        require(verify_leg(self.root,state)==self.folder,'mission leg mismatch')
        self.current = HostedRun(self.host)
        self.current.arm(self.folder)
