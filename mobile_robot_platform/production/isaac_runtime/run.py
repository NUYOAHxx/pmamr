"""Run single or coordinated courses in one Isaac Sim 5.1.0 stage."""
from contextlib import ExitStack
import argparse
from pathlib import Path
import re
import socket
import sys
import time

from vehicle_core.course import DT, digest, require, verify_run, write_json
from vehicle_core.clearance import capture
from vehicle_core.approach import guard_braking
from vehicle_core.casters import layout, advance
from vehicle_core.drive import Actuation, motion_step, measured_twist
from vehicle_core.fleet import load_fleet
from vehicle_core.departure import DepartureQueue
from vehicle_core.model import STOP, raw_pose
from vehicle_core.perception import SCAN_PERIOD_STEPS
from vehicle_core.protocol import NANO, Ownership, Wire
from vehicle_core.recorder import FrameLog
from vehicle_core.telemetry import ACTIVE, SweepLog
from vehicle_core.traffic import add_peers, alignment_box, check_sweeps, fleet_view, parking_boxes, yield_set


class Channel:
    def __init__(self, stack, scene, folder, version):
        require('native_sensors' not in scene.case.settings or scene.preflight.get('runtime')=='full_kit_extension',
                'native sensors require the Full Kit extension')
        self.scene = scene
        self.model = scene.model
        self.name = scene.case.robot
        self.group = scene.case.settings.get('fleet', {})
        self.folder = folder
        self.control = Ownership(digest(folder / 'case.json'), self.model, defer_reset='shared_start' in self.group,
                                 low_rtf=scene.case.settings.get('low_rtf',False),
                                 bay=bool(scene.case.settings.get('comparison',{}).get('entry_distance_m')),
                                 slope=getattr(scene.case,'entry_slope',0.),turn=getattr(scene.case,'turn',0.))
        if 'entry_options' in scene.case.settings.get('comparison',{}):
            from vehicle_core.live_bay import Watch
            self.control.watch = Watch(scene.case)
        self.sample = None
        self.arrival = None
        self.sweeps = SweepLog(scene.case.settings.get('measurement_range_m', 3.))
        self.blocked = None
        self.retreat = None
        self.frames = FrameLog(stack,folder/'raw_gt.jsonl',scene.case.settings.get('low_rtf',False))
        write_json(folder / 'isaac_preflight.json', dict(scene.preflight, version=version,
                                                        case_sha256=self.control.digest))
        path = folder / 'io.sock'
        self.server = stack.enter_context(socket.socket(socket.AF_UNIX, socket.SOCK_STREAM))
        self.server.bind(str(path))
        stack.callback(path.unlink)
        self.server.listen(1)
        self.server.setblocking(False)
        self.stack = stack
        self.wire = None
        self.deadline = time.monotonic() + 180
        self.actual = Actuation.stopped(self.model)
        self.spins = [0.] * len(self.model.wheels)
        self.caster_angles = [(0.,0.) for _ in layout(self.model)]
        self.sequence = self.collisions = 0
        self.last_scan = None
        self.scan_offset = 0
        self.waiting = False
        self.alignment = None
        self.released = not self.group

    def reset_at_start(self):
        require(not self.scene.chassis_hits(self.scene.start), 'reset obstructed')
        self.scene.set_pose(self.scene.start)
        self.previous = self.scene.pose()
        self.actual = Actuation.stopped(self.model)
        self.spins = [0.] * len(self.model.wheels)
        self.caster_angles = [(0.,0.) for _ in layout(self.model)]
        self.reset = True

    def receive(self, stamp, wall):
        self.frames.check()
        self.wall_ns = round(wall*1e9)
        self.wire_ms = []
        self.sweep_log = None
        control = self.control
        self.dt = control.check_clock(stamp, wall)
        self.reset = False
        if self.wire is None:
            try:
                client, _ = self.server.accept()
                self.wire = Wire(client)
                self.stack.callback(self.wire.close)
                self.deadline = wall + 5
            except BlockingIOError:
                pass
        if self.wire and self.dt:
            for message in self.wire.poll():
                if control.receive(message, wall, self.actual.twist):
                    self.reset_at_start()
                if isinstance(message, dict) and message.get('kind') == 'drive' and 'sent_wall_ns' in message:
                    delay = time.monotonic_ns() - message['sent_wall_ns']
                    if delay >= 0:
                        self.wire_ms.append(delay/1e6)
            # A terminal command can arrive in the same read as EOF.
            require(not control.fault, f'{self.name}: {control.fault}')
            require(not self.wire.closed, 'ROS feedback channel disconnected')
        require(control.connected or wall <= self.deadline, 'ROS handshake timed out')
        self.demand = control.target(wall)
        require(not control.fault, f'{self.name}: {control.fault}')
        require(self.released or control.phase in ('idle', 'ready'), 'movement before dispatch')
        self.previous = self.scene.pose()
        if self.group:
            self.alignment = alignment_box(self.model, self.previous, self.scene.goal, control.phase,
                                           self.actual.twist, self.demand, self.alignment is not None)
        prediction = self.actual.twist
        if prediction == STOP or (self.waiting and self.demand != STOP):
            prediction = self.demand
        return self.model, self.previous, prediction

    def record_block(self, kind, hits):
        center = self.scene.case.map_from_world.compose(self.model.center(self.previous))
        self.collisions += 1
        self.blocked = dict(kind=kind,hits=list(hits),stamp_ns=self.control.stamp,
                            center_map=[center.x,center.y,center.yaw],phase=self.control.phase)

    def propose(self, waiting):
        watch = self.control.watch
        if watch and watch.pending and watch.phase==self.control.phase and watch.phase in ('insert','exit','turn','depart'):
            waiting = True
        self.waiting = waiting
        command = STOP if waiting else self.demand
        self.candidate, self.next_state, distance = motion_step(
            self.model, self.previous, self.actual, command, self.dt)
        hits = self.scene.chassis_hits(self.previous, distance)
        if hits:
            self.record_block('static',hits)
            raise ValueError(f'{self.name} blocked static sweep: {hits}')
        return self.model.envelope_pose(self.previous), distance

    def commit(self):
        actual, previous = self.next_state, self.actual
        rates = actual.rates if self.model.steering else tuple(
            (old + new) / 2 for old, new in zip(previous.rates, actual.rates))
        spins = [pos + self.dt * rate for pos, rate in zip(self.spins, rates)]
        steers, self.spins = self.scene.set_wheels(actual, spins)
        if self.candidate != self.previous:
            self.scene.set_pose(self.candidate)
        raw = self.scene.raw()
        self.pose = raw_pose(raw)
        if self.caster_angles:
            angles = [advance(c,q,self.previous,self.pose)
                      for c,q in zip(layout(self.model),self.caster_angles)]
            if self.reset or angles != self.caster_angles:
                self.scene.set_casters(angles)
            self.caster_angles = angles
        measured = measured_twist(self.previous, self.pose, self.dt)
        require(abs(raw['xyz'][2] - self.scene.floor_z) <= 1e-6 and max(abs(value) for value in raw['xyzw'][:2]) <= 1e-6,
                'vehicle USD world pose left the planar model')
        require(self.model.holonomic or abs(measured.vy) <= 1e-6, 'differential USD shows lateral motion')
        self.actual = actual
        self.sequence += 1
        control = self.control
        if self.group:
            self.alignment = alignment_box(self.model, self.pose, self.scene.goal, control.phase,
                                           actual.twist, self.demand, self.alignment is not None)
        self.sample = dict(raw, kind='sample', seq=self.sequence, stamp_ns=control.stamp, phase=control.phase,
                           caster_angles=self.caster_angles, phase_stamp_ns=control.phase_stamp, reset=self.reset, coverage_ok=True,
                           collision_count=0, current_hits=[], sweep_hits=[], fault=None,
                           source_ns=control.command_stamp, model=self.model.name,
                           actuation=actual.mode, demand_vxyw=list(self.demand.vector),
                           drive_vxyw=list(actual.twist.vector), wheel_rad_s=list(actual.rates),
                           wheel_position_rad=self.spins, steer_rad=steers, measured_vxyw=list(measured.vector),
                           steer_rad_s=[(new-old)/self.dt for new, old in zip(steers, previous.steers)],
                           dispatched=self.released, queued=control.queued, yielding=self.waiting)
        if control.watch:
            self.sample['gate_index'] = control.watch.index
            if control.watch.pending and control.phase==control.watch.phase:
                self.sample['gate_request'] = control.watch.pending
        if self.alignment:
            center, hx, hy = self.alignment
            self.sample['alignment_world'] = [center.x, center.y, center.yaw, hx, hy]
        if self.retreat:
            self.sample['retreat'] = self.retreat
        if control.phase == ('exit' if control.transitions.get('settle')=='exit' else 'done') and self.arrival is None:
            require(actual.twist == STOP and not any(actual.rates), 'arrival measurement requires stopped wheels')
            record = capture(self.scene.case.settings, self.model, self.sample,
                             self.scene.preflight['colliders']['obstacles'], self.scene.overlap)
            path = self.folder / 'arrival.json'
            write_json(path, record)
            self.sample['arrival_sha256'] = digest(path)
            self.arrival = record['report']
            if self.arrival['envelope_overlap'] or self.arrival['margin_hits']:
                self.collisions += 1
                raise ValueError(f'{self.name} unsafe arrival envelope: {self.arrival}')
        if self.sweep_log is not None:
            self.sample['minimum_mm'] = {k:round(getattr(self.sweeps,k).bound*1000,1) for k in self.sweep_log}
        evidence = dict(self.sample, wall_ns=self.wall_ns, wire_ms=self.wire_ms)
        if self.sweep_log is not None:
            evidence['sweep_log'] = self.sweep_log
        self.frames.append(evidence)

    def publish(self, channels, complete, parked=None):
        if not self.wire:
            return
        self.sample['fleet_done'] = complete
        if self.arrival:
            self.sample['arrival'] = self.arrival
        due = self.sequence % SCAN_PERIOD_STEPS == self.scan_offset
        if self.reset or self.last_scan is None or due:
            rings = self.scene.scan(self.pose)
            peers = [(other.model, other.pose) for other in channels.values() if other is not self]
            if parked:
                world = self.scene.case.map_from_world.inverse()
                peers.extend((model, world.compose(base)) for model, base in parked.values())
            if peers:
                self.sample['scene_rings'] = [ring[:] for ring in rings]
            self.sample['scan_rings'] = add_peers(rings, self.model, self.pose, peers)
            if peers:
                self.sample['peer_turns'] = [other.sample['alignment_world'] for other in channels.values()
                                             if other is not self and other.alignment is not None]
                self.sample['fleet_view'] = fleet_view(channels, parked)
            if self.control.watch and self.control.phase in ('nav','insert','settle','exit','turn','depart'):
                from vehicle_core.perception import project_rings
                center = self.scene.case.map_from_world.compose(self.model.center(self.pose))
                self.control.watch.update(center,project_rings(self.sample['scan_rings'],self.model,False)[0],
                                          self.control.stamp,self.control.phase)
            self.last_scan = self.sequence
        self.wire.send(self.sample)


def dispatch(channels, queue=None, states=None):
    if queue is not None:
        rows = {name: channel.sample for name, channel in channels.items()}
        name = queue.candidate(rows) if all(rows.values()) else None
        if name:
            channel = channels[name]
            channel.control.release()
            channel.reset_at_start()
            channel.released = True
            states[name] = channel.model, channel.previous, STOP
            # A transfer changes both endpoints for every observer.
            for observer in channels.values():
                observer.last_scan = None
            queue.advance()
        return
    if any(channel.control.phase == 'idle' for channel in channels.values()):
        return
    for channel in channels.values():
        channel.released = True


class CourseLoop:
    """One callback per physical step. No application, sleep or simulation ownership."""
    def __init__(self, scene, channels):
        self.scene, self.channels = scene, channels
        from vehicle_core.recovery import Retreat
        bays = scene.case.settings.get('fleet',{}).get('pullouts',{})
        self.recovery = Retreat(bays,scene.case.settings['fleet'].get('zones')) if bays else None
        static_boxes = parking_boxes(scene.case.settings)
        gap = scene.case.settings['clearance_m']['vehicle']
        queue = None
        if 'shared_start' in scene.case.settings.get('fleet', {}):
            queue = DepartureQueue(scene.case.settings, {name: ch.model for name, ch in channels.items()})
        order = sorted(channels, key=lambda name: (-channels[name].group.get('task', {}).get('priority', 0), name))
        for index, name in enumerate(order):
            channels[name].scan_offset = index % SCAN_PERIOD_STEPS
        self.options = static_boxes, gap, queue, order
        self.deadline = None

    def tick(self, stamp, wall):
        scene, channels = self.scene, self.channels
        static_boxes, gap, queue, order = self.options
        require(self.deadline is None, 'course already finished')
        require(not scene.changed_environment, f'static USD changed: {scene.changed_environment}')
        states = {name: channel.receive(stamp, wall) for name, channel in channels.items()}
        if not all(channel.dt for channel in channels.values()):
            return False
        dispatch(channels, queue, states)
        map_states = {name: (model, scene.case.map_from_world.compose(pose), twist)
                      for name, (model, pose, twist) in states.items()}
        map_states.update({name: (model, pose, STOP) for name, (model, pose) in scene.parked.items()})
        zones = scene.case.settings.get('fleet', {}).get('zones', {})
        aligning = {}
        for name, channel in channels.items():
            if channel.alignment:
                center, hx, hy = channel.alignment
                aligning[name] = scene.case.map_from_world.compose(center), hx, hy
        waiting = yield_set(map_states, order + list(scene.parked), zones, aligning, gap) if len(map_states) > 1 else set()
        if self.recovery:
            self.recovery.update(stamp,channels,map_states,order,waiting,gap)
            active = self.recovery.active
            if active and active['state'] in ('retreat', 'hold'):
                # Replan priority against the held vehicle's real stationary envelope.
                # Its old request must not keep the other vehicle blocked in the zone.
                hold = active['winner'] if active['state'] == 'retreat' else active['owner']
                if channels[hold].actual.twist == STOP:
                    model, pose, _ = map_states[hold]
                    map_states[hold] = model, pose, STOP
                    waiting = yield_set(map_states, order + list(scene.parked), zones, aligning, gap)
                    waiting.add(hold)
        moves = {name: channel.propose(name in waiting) for name, channel in channels.items()}
        all_moves = {**static_boxes, **moves}
        def blocked(left,right):
            for name,other in ((left,right),(right,left)):
                if name in channels:
                    channels[name].record_block('peer',[other])
        check_sweeps(all_moves, gap, blocked)
        guard_braking(channels, static_boxes, gap, blocked)
        for channel in channels.values():
            if channel.control.phase in ACTIVE:
                channel.sweep_log = channel.sweeps.step(channel, all_moves)
        for channel in channels.values():
            channel.commit()
        complete = all(channel.control.phase == 'done' for channel in channels.values())
        for channel in channels.values():
            channel.publish(channels, complete, scene.parked)
        if complete:
            self.deadline = wall + 2
        return complete

    def drained(self, wall):
        for channel in self.channels.values():
            if not channel.wire.closed:
                channel.wire.poll()
        if all(channel.wire.closed for channel in self.channels.values()):
            return True
        if wall < self.deadline:
            return False
        require(not any(channel.wire.tx for channel in self.channels.values()), 'final feedback not delivered')
        return True


def serve(app, scene, channels, render):
    loop = CourseLoop(scene, channels)
    next_tick = time.monotonic()
    while app.is_running():
        scene.simulation.step(render=render)
        if loop.tick(round(scene.simulation.current_time * NANO), time.monotonic()):
            while not loop.drained(time.monotonic()):
                time.sleep(.01)
            return
        next_tick = max(next_tick + DT, time.monotonic())
        time.sleep(max(0., next_tick - time.monotonic()))
    raise RuntimeError('Isaac closed before all vehicles finished')


def verify_install(root):
    version = (root / 'VERSION').read_text(encoding='utf-8').strip()
    require(re.match(r'^5\.1\.0(?:$|[+\-\s])', version), f'expected Isaac Sim 5.1.0, found {version}')
    require(Path(sys.executable).resolve().is_relative_to(root), 'use this installation’s python.sh')
    return version


def run_inputs(run_dir):
    fleet = (run_dir / 'fleet.json').is_file()
    if fleet:
        cases = load_fleet(run_dir)
    else:
        case = verify_run(run_dir)
        require('fleet' not in case.settings, 'start all vehicles together from the fleet root')
        cases = {case.robot: case}
    folders = {name: run_dir / name if fleet else run_dir for name in cases}
    require(not any((folder / 'raw_gt.jsonl').exists() for folder in folders.values()), 'run already used')
    return cases, folders


def save_results(folders, channels, fault):
    for name, folder in folders.items():
        channel = channels.get(name)
        if channel and fault:
            channel.control.stop(fault)
        write_json(folder / 'isaac_result.json', dict(
            status='failed' if fault else 'done', fault=fault, case_sha256=digest(folder / 'case.json'),
            blocked=getattr(channel,'blocked',None),
            isolated_failure=getattr(channel,'isolated_failure',None),
            last_seq=channel.sequence if channel else 0, collision_count=channel.collisions if channel else 0))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run', type=Path, required=True)
    parser.add_argument('--isaac-root', type=Path, required=True)
    parser.add_argument('--gui', action='store_true')
    args = parser.parse_args()
    run_dir = args.run.resolve()
    cases, folders = run_inputs(run_dir)
    app = None
    channels = {}
    fault = 'runtime interrupted'
    with (run_dir / 'isaac.started').open('x'):
        try:
            version = verify_install(args.isaac_root.resolve())
            from isaacsim import SimulationApp
            app = SimulationApp({'headless': not args.gui})
            from isaac_runtime.scene import Scene
            first, *others = cases.values()
            scene = Scene(app, first, others)
            with ExitStack() as stack:
                for name, vehicle in scene.vehicles.items():
                    channels[name] = Channel(stack, vehicle, folders[name], version)
                serve(app, scene, channels, args.gui)
            fault = None
        except Exception as exc:
            fault = f'{type(exc).__name__}: {exc}'
            raise
        finally:
            save_results(folders, channels, fault)
            if app:
                app.close()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
