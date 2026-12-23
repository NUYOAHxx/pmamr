"""Run single or coordinated courses in one Isaac Sim 5.1.0 stage."""
from contextlib import ExitStack
import argparse
from math import hypot
from dataclasses import replace
from vehicle_core.joint_drive import stationary
from pathlib import Path
import re
import socket
import sys
import time

from vehicle_core.course import DT, digest, require, verify_run, write_json
from vehicle_core.clearance import capture
from vehicle_core.approach import guard_braking
from vehicle_core.casters import layout, advance
from vehicle_core.drive import Actuation, motion_step, measured_twist, measured_drive
from vehicle_core.fleet import load_fleet
from vehicle_core.departure import DepartureQueue
from vehicle_core.model import STOP, Pose, raw_pose
from vehicle_core.perception import SCAN_PERIOD_STEPS
from vehicle_core.protocol import NANO, Ownership, Wire
from vehicle_core.recorder import FrameLog
from vehicle_core.telemetry import ACTIVE, SweepLog
from vehicle_core.traffic import add_peers, alignment_box, check_sweeps, fleet_view, parking_boxes, TrafficQueue


class Channel:
    def __init__(self, stack, scene, folder, version):
        require('native_sensors' not in scene.case.settings or scene.preflight.get('runtime')=='full_kit_extension',
                'native sensors require the Full Kit extension')
        self.scene = scene
        self.physical = getattr(scene,'physical',None)
        if self.physical:
            self.physical.observe(0.)
            self.unresponsive = 0.
            self.drive_snapshot = None
            self.pose = scene.pose()
            stack.callback(self.physical.stop)
        self.model = scene.model
        from vehicle_core.mounted_navigation import sources
        self.mounted_navigation = sources(self.model, scene.case.settings)
        self.name = scene.case.robot
        self.group = scene.case.settings.get('fleet', {})
        self.folder = folder
        self.destinations = [self.model.envelope_pose(self.model.base(Pose(*v['goal_center_map'])))
                             for v in self.group.get('patrol', [])]
        self.control = Ownership(digest(folder / 'case.json'), self.model, visits=len(self.destinations) or 1, defer_reset='shared_start' in self.group,
                                 travel_policy=scene.case.settings.get('travel_policy'),
                                 low_rtf=scene.case.settings.get('low_rtf',False),
                                 bay=bool(scene.case.settings.get('comparison',{}).get('entry_distance_m')),
                                 slope=getattr(scene.case,'entry_slope',0.),turn=getattr(scene.case,'turn',0.))
        if 'entry_options' in scene.case.settings.get('comparison',{}):
            from vehicle_core.live_bay import Watch
            self.control.watch = Watch(scene.case)
        self.sample = None
        self.travel_request = None
        self.wait_reason = ""
        self.wait_since = 0
        self.arrival = None
        self.sweeps = SweepLog(scene.case.settings.get('measurement_range_m', 3.))
        self.blocked = None
        self.retreat = None
        self.mounted_scans = None
        if self.model.design.scan_record:
            from vehicle_core.sensor_coverage import coverage, scanners, layout as sensor_layout
            self.mounted_scans = FrameLog(stack,folder/'mounted_scans.jsonl',True)
            write_json(folder/'mounted_sensors.json',dict(geometry=scanners(sensor_layout(self.model)),
                       coverage=coverage(self.model), source='simulated independent rays',
                       convention='base_link -180..179 deg, -1 blind, null no return, ranges in metres'))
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
        if not self.physical:
            self.scene.set_pose(self.scene.start)
        else:
            self.physical.positions = [0.]*len(self.model.wheels)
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
        if self.physical and self.dt:
            self.physical.observe(self.dt)
            self.measured = measured_twist(self.pose,self.scene.pose(),self.dt)
            odom = measured_drive(self.model,self.physical.rates,self.physical.angles)
            self.drive_snapshot = dict(stamp_ns=stamp,phase=control.phase, wheel_target=list(self.actual.rates),
                                       wheel_measured=self.physical.rates,measured=list(self.measured.vector),
                                       wheel_odometry=list(odom.vector),
                                       velocity_gap_m_s=hypot(odom.v-self.measured.v,odom.vy-self.measured.vy))
            self.physical.data.update(wheel_odometry=list(odom.vector),
                                      velocity_gap_m_s=self.drive_snapshot['velocity_gap_m_s'])
            # Both encoders can report movement while the body remains pinned.
            pinned = self.actual.twist.speed>.08 and odom.speed>.05 and self.measured.speed<.005
            self.unresponsive = self.unresponsive+self.dt if pinned else 0.
            require(self.unresponsive<2.,'驱动轮持续转动但车辆未前进，请检查接触、摩擦和阻挡')
            require(self.measured.speed<=max(self.model.forward,self.model.reverse,self.model.lateral)+.001
                    and abs(self.measured.w)<=self.model.yaw_rate+.001,'原车速度超限或位姿跳变')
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
                prior = control.visit
                if isinstance(message,dict) and message.get('kind') in ('refuge','resumed'):
                    expected = 'retreat' if message['kind']=='refuge' else 'resume'
                    require(self.retreat and self.retreat['state']==expected
                            and message.get('token')==self.retreat['token'],
                            f'{self.name} 退让回执与当前调度不一致')
                if self.physical and isinstance(message,dict) and (
                        message.get('kind') in ('gate','reset','advance','refuge','resumed') or
                        (message.get('kind')=='phase' and message.get('phase')!='nav_stop')):
                    require(stationary(dict(physical=True, measured_vxyw=self.measured.vector,
                                            wheel_rad_s=self.physical.rates,steer_rad_s=self.physical.turn_rates)),
                            '原车尚未停稳，禁止切换控制阶段')
                if control.receive(message, wall, self.actual.twist):
                    self.reset_at_start()
                if control.visit != prior:
                    from vehicle_core.patrol import select_visit
                    require(self.arrival is not None, 'patrol advanced before measured arrival')
                    select_visit(self.scene.case, control.visit)
                    self.scene.goal = self.scene.world_from_map.compose(self.model.base(self.scene.case.goal))
                    self.last_scan = self.arrival = self.alignment = None
                    self.released = False
                if isinstance(message, dict) and message.get('kind') == 'drive' and 'sent_wall_ns' in message:
                    self.travel_request = message.get('travel_request')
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
        prediction = self.measured if self.physical and self.dt else self.actual.twist
        if prediction == STOP or (self.waiting and self.demand != STOP):
            prediction = self.demand
        return self.model, self.previous, prediction

    def record_block(self, kind, hits):
        center = self.scene.case.map_from_world.compose(self.model.center(self.previous))
        self.collisions += 1
        self.blocked = dict(kind=kind,hits=list(hits),stamp_ns=self.control.stamp,
                            center_map=[center.x,center.y,center.yaw],phase=self.control.phase,
                            visit=self.control.visit if self.destinations else None)

    def propose(self, waiting):
        watch = self.control.watch
        if watch and watch.pending and watch.phase==self.control.phase and watch.phase in ('insert','exit','turn','depart'):
            waiting = True
        self.waiting = waiting
        command = STOP if waiting else self.demand
        self.candidate, self.next_state, distance = motion_step(
            self.model, self.previous, self.actual, command, self.dt)
        if self.physical:
            # Use measured motion for sweep coverage. The predicted pose is never applied.
            radius = max(hypot(x,y) for x,y in self.model.footprint)
            distance = max(distance,self.dt*(self.measured.speed + abs(self.measured.w)*radius))
            error = max(abs(a-b) for a,b in zip(self.physical.angles,self.next_state.steers))
            if error>.02 and self.actual.twist==STOP:
                self.next_state = replace(self.next_state,twist=STOP,rates=(0.,)*len(self.model.wheels),mode='aligning')
            require(self.actual.twist==STOP or error<.1,'原车舵角跟踪偏差过大')
        if self.scene.case.settings.get('keepouts'):
            from vehicle_core.workspace_plan import keepout_hit
            case = self.scene.case
            hit = keepout_hit(self.model,case.map_from_world.compose(self.previous),case.settings['keepouts'],distance)
            if hit:
                self.record_block('keepout',[f'禁行区 {hit}'])
                raise ValueError(f'{self.name} 即将进入禁行区 {hit}')
        hits = self.scene.chassis_hits(self.previous, distance)
        if hits:
            self.record_block('static',hits)
            raise ValueError(f'{self.name} blocked static sweep: {hits}')
        return self.model.envelope_pose(self.previous), distance

    def commit(self):
        actual, previous = self.next_state, self.actual
        if self.physical:
            drive = self.physical
            drive.write(actual,previous,self.dt)
            raw = drive.raw
            self.pose = raw_pose(raw)
            measured = self.measured
            self.spins = drive.positions[:]
            steers = drive.angles[:]
        else:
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
        reason = ""
        if control.phase == "ready" and not self.released:
            reason = getattr(self, "reservation_wait", "") or "等待调度放行"
        elif self.retreat:
            stage = {'retreat':'驶往退让位','hold':'在退让位等待','resume':'恢复原导航目标'}[self.retreat['state']]
            reason = f"{stage} · 让行 {self.retreat['winner']}"
        elif getattr(self,'traffic_reason',''):
            reason = self.traffic_reason
        elif self.waiting:
            reason = "交通让行"
        elif actual.mode in ("aligning", "braking_for_steer", "unreachable"):
            reason = {"aligning": "舵轮对正", "braking_for_steer": "对舵前制动",
                      "unreachable": "当前转向指令不可达"}[actual.mode]
        if reason != self.wait_reason:
            self.wait_reason, self.wait_since = reason, control.stamp
        self.sample = dict(raw, kind='sample', seq=self.sequence, stamp_ns=control.stamp, phase=control.phase,
                           caster_angles=self.caster_angles, phase_stamp_ns=control.phase_stamp, reset=self.reset, coverage_ok=True,
                           collision_count=0, current_hits=[], sweep_hits=[], fault=None,
                           source_ns=control.command_stamp, model=self.model.name,
                           actuation=actual.mode, demand_vxyw=list(self.demand.vector),
                           drive_vxyw=list(actual.twist.vector), wheel_rad_s=list(actual.rates),
                           wheel_position_rad=self.spins, steer_rad=steers, measured_vxyw=list(measured.vector),
                           steer_rad_s=[(new-old)/self.dt for new, old in zip(steers, previous.steers)],
                           dispatched=self.released, queued=control.queued, yielding=self.waiting)
        if self.physical:
            from vehicle_core.protocol import validate_sample
            self.sample.update(physical=drive.data,wheel_rad_s=drive.rates,steer_rad_s=drive.turn_rates)
            validate_sample(self.sample,self.model,self.scene.case.settings.get('travel_policy'))
        if reason:
            self.sample.update(wait_reason=reason, wait_since_ns=self.wait_since)
        if control.phase == "nav" and self.travel_request in ("start", "bend", "obstacle", "clear"):
            self.sample["travel_request"] = self.travel_request
        if self.destinations:
            if getattr(self,"alternate",False):
                self.sample["alternate"] = True
            self.sample['visit'] = control.visit
            self.sample['visit_count'] = len(self.destinations)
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
            require(actual.twist == STOP and not any(actual.rates) and (not self.physical or stationary(self.sample)), 'arrival measurement requires stopped wheels')
            record = capture(self.scene.case.settings, self.model, self.sample,
                             self.scene.preflight['colliders']['obstacles'], self.scene.overlap)
            path = self.folder / (f'arrival-{control.visit:03}.json' if self.destinations else 'arrival.json')
            write_json(path, record)
            self.sample['arrival_sha256'] = digest(path)
            self.arrival = record['report']
            if self.destinations:
                from vehicle_core.patrol import check_arrival
                check_arrival(self.scene.case, self.pose, self.arrival)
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
            peers = [(other.model, other.pose) for other in channels.values() if other is not self]
            if parked:
                world = self.scene.case.map_from_world.inverse()
                peers.extend((model, world.compose(base)) for model, base in parked.values())
            mounted = getattr(self, 'mounted_navigation', None)
            if mounted or getattr(self, 'mounted_scans', None):
                from vehicle_core.sensor_coverage import sample
                frame = sample(self.model, self.pose, self.scene.ray, peers, self.sample['stamp_ns'])
                if self.mounted_scans:
                    self.mounted_scans.append(frame)
                if mounted:
                    require(not peers and not self.control.watch, 'unsupported mounted scan consumer')
                    self.sample['mounted_scan'] = frame
                    self.last_scan = self.sequence
                    self.wire.send(self.sample)
                    return
            rings = self.scene.scan(self.pose)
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
        self.traffic = TrafficQueue()
        self.recovery = Retreat(bays,scene.case.settings.get('fleet',{}).get('zones')) if len(channels)>1 else None
        static_boxes = parking_boxes(scene.case.settings)
        gap = scene.case.settings['clearance_m']['vehicle']
        queue = None
        if 'shared_start' in scene.case.settings.get('fleet', {}):
            queue = DepartureQueue(scene.case.settings, {name: ch.model for name, ch in channels.items()})
        order = sorted(channels, key=lambda name: (-channels[name].group.get('task', {}).get('priority', 0), name))
        for index, name in enumerate(order):
            channels[name].scan_offset = index % SCAN_PERIOD_STEPS
        self.supply = None
        if scene.case.settings.get("fleet", {}).get("supply"):
            from vehicle_core.supply import Supply
            self.supply = Supply(channels)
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
        if 'patrol' in scene.case.settings.get('fleet', {}):
            from vehicle_core.patrol import reservations
            if all(c.control.phase != 'idle' for c in channels.values()):
                permitted = self.supply.update(stamp, gap) if self.supply else None
                reservations(channels, order, gap, permitted)
        else:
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
        parked = set(scene.parked) | {k for k,c in channels.items() if c.control.phase != 'nav'}
        waiting = self.traffic.decide(stamp, map_states, order + list(scene.parked), zones, aligning,
                                      gap, parked) if len(map_states)>1 else set()
        reasons = self.traffic.reasons
        if self.recovery:
            self.recovery.update(stamp,channels,map_states,order,waiting,gap,self.traffic.blockers)
            reasons.update(self.recovery.notices)
            active = self.recovery.active
            if active and active['state'] in ('retreat', 'hold'):
                # Replan priority against the held vehicle's real stationary envelope.
                # Its old request must not keep the other vehicle blocked in the zone.
                hold = active['winner'] if active['state'] == 'retreat' else active['owner']
                if channels[hold].actual.twist == STOP:
                    model, pose, _ = map_states[hold]
                    map_states[hold] = model, pose, STOP
                    waiting = self.traffic.decide(stamp, map_states, order + list(scene.parked), zones,
                                                  aligning, gap, parked | {hold})
                    reasons = self.traffic.reasons
                    waiting.add(hold)
                reasons[hold] = f"等待 {active['owner']} 驶入退让位" if hold==active['winner'] else f"退让位等待 {active['winner']} 驶离"
        for name, channel in channels.items():
            channel.traffic_reason = reasons.get(name, '')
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
        complete = all(channel.control.phase == 'done' and
                       getattr(channel.control,'visit',0)+1 == getattr(channel.control,'visits',1)
                       for channel in channels.values())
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
        last = None
        sample = getattr(channel, 'sample', None)
        if fault and sample:
            center = channel.scene.case.map_from_world.compose(channel.model.center(raw_pose(sample)))
            last = dict(stamp_ns=sample['stamp_ns'], phase=sample['phase'], visit=sample.get('visit'),
                        center_map=[center.x,center.y,center.yaw], wait=sample.get('wait_reason'))
        write_json(folder / 'isaac_result.json', dict(
            status='failed' if fault else 'done', fault=fault, case_sha256=digest(folder / 'case.json'),
            blocked=getattr(channel,'blocked',None), last_sample=last,
            last_drive=getattr(channel,'drive_snapshot',None),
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
