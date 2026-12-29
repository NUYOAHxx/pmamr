"""Local ROS/Kit transport and single-trial, fail-closed command ownership."""
import json
from math import cos, hypot, isfinite, sin

from vehicle_core.course import COMMAND_TIMEOUT, FEEDBACK_TIMEOUT
from vehicle_core.drive import contacts
from vehicle_core.model import MODEL, STOP, Twist


NANO = 1_000_000_000
CONTROL_PHASES = ('nav', 'fine', 'insert', 'exit', 'turn', 'depart')
NEXT_PHASE = {'ready': 'nav', 'nav': 'nav_stop', 'nav_stop': 'fine', 'fine': 'settle', 'settle': 'done'}
BAY_PHASE = dict(NEXT_PHASE, fine='insert', insert='settle', settle='exit', exit='done')
TURN_PHASE = dict(BAY_PHASE,exit='turn',turn='depart',depart='done')
TARGET_FAILURE_PHASE = {'exit_blocked':'settle','gate_blocked':'nav','turn_timeout':'turn','turn_deviation':'turn',
                        'depart_timeout':'depart','depart_deviation':'depart','insert_timeout':'insert','exit_timeout':'exit',
                        'insert_deviation':'insert','exit_deviation':'exit', 'nav_aborted':'nav_stop', 'capture_missed':'nav_stop',
                        'navigation_timeout':'nav', 'precision_timeout':'fine',
                        'goal_rejected':'ready'}
MAX_PENDING = 512 * 1024


class Wire:
    def __init__(self, sock):
        self.sock = sock
        self.sock.setblocking(False)
        self.rx = bytearray()
        self.tx = bytearray()
        self.closed = False

    def send(self, message):
        encoded = (json.dumps(message, separators=(',', ':'), allow_nan=False) + '\n').encode()
        if self.closed or len(self.tx) + len(encoded) > MAX_PENDING:
            raise ConnectionError('socket closed or outbound feedback stalled')
        self.tx.extend(encoded)
        self.flush()

    def flush(self):
        if self.tx:
            try:
                written = self.sock.send(self.tx)
                del self.tx[:written]
            except BlockingIOError:
                pass

    def poll(self):
        self.flush()
        for _ in range(8):
            try:
                block = self.sock.recv(65536)
            except BlockingIOError:
                break
            if not block:
                self.closed = True
                break
            self.rx.extend(block)
            if len(self.rx) > MAX_PENDING:
                raise ConnectionError('inbound data exceeded the frame buffer')
        lines = self.rx.split(b'\n')
        self.rx = lines.pop()
        return [json.loads(line) for line in lines]

    def close(self):
        self.closed = True
        self.sock.close()


def check_travel(policy, phase, twist):
    if policy not in (None, 'standard', 'axis', 'omni', 'no_strafe'):
        raise ValueError('unsupported travel policy, prepare the run again')
    if policy == 'no_strafe' and abs(twist.vy) > 1e-7:
        raise ValueError(f'lateral motion outside permitted axes during {phase}')


class Ownership:
    def __init__(self, case_digest, model=MODEL, defer_reset=False, low_rtf=False, bay=False, slope=0., turn=0., visits=1,
                 travel_policy=None, feedback_timeout=FEEDBACK_TIMEOUT):
        if not 0 < feedback_timeout <= FEEDBACK_TIMEOUT:
            raise ValueError('invalid feedback timeout')
        self.feedback_timeout = feedback_timeout
        self.travel_policy = travel_policy
        self.visit, self.visits = 0, visits
        self.transitions = TURN_PHASE if turn else BAY_PHASE if bay else NEXT_PHASE
        self.slope, self.turn = slope, turn
        self.low_rtf = low_rtf
        self.refuge = self.resumed = None
        self.defer_reset = defer_reset
        self.queued = False
        self.digest = case_digest
        self.model = model
        self.phase = 'idle'
        self.phase_stamp = 0
        self.fault = None
        self.connected = False
        self.seq = 0
        self.ack = 0
        self.ack_wall = 0.0
        self.command_stamp = None
        self.command_wall = 0.0
        self.last_drive_ack = 0
        self.last_source_ns = 0
        self.demand = STOP
        self.stamp = None
        self.stamp_wall = 0.0
        self.target_failure = None
        self.watch = None

    def stop(self, reason):
        if self.fault is None:
            self.fault = str(reason)
            self.phase = 'fault'
        self.demand = STOP

    def check_clock(self, stamp, wall):
        if type(stamp) is not int or stamp < 0:
            self.stop('invalid simulation clock')
        elif self.stamp is None or stamp > self.stamp:
            if self.stamp is not None and self.connected and wall - self.stamp_wall > self.feedback_timeout:
                self.stop('simulation clock stalled between updates')
            if self.stamp is not None and (stamp - self.stamp) / NANO > 0.05:
                self.stop('simulation clock skipped the integration interval')
            dt = (stamp - self.stamp) / NANO if self.stamp is not None else 0.0
            self.stamp, self.stamp_wall = stamp, wall
            return dt
        elif stamp < self.stamp:
            self.stop('simulation clock moved backwards')
        elif wall - self.stamp_wall > self.feedback_timeout:
            self.stop('simulation clock stalled')
        return 0.0

    def receive(self, msg, wall, actual):
        # Check the old leases before queued messages can renew them.
        self.target(wall)
        if self.fault:
            return False
        try:
            return self._receive(msg, wall, actual)
        except (KeyError, TypeError, ValueError, OverflowError) as exc:
            self.stop(f'command rejected: {exc}')
            return False

    def _receive(self, msg, wall, actual):
        if not isinstance(msg, dict):
            raise ValueError('non-object control message')
        seq, ack, kind = msg['seq'], msg['ack_ns'], msg['kind']
        if type(seq) is not int or seq != self.seq + 1:
            raise ValueError('control sequence mismatch')
        if type(ack) is not int or not (self.ack <= ack <= self.stamp) or self.stamp - ack > self.feedback_timeout * NANO:
            raise ValueError('stale or invalid feedback acknowledgement')
        self.seq = seq
        if ack > self.ack:
            self.ack, self.ack_wall = ack, wall
        if kind == 'hello' and not self.connected and msg['case_sha256'] == self.digest:
            self.connected = True
            return False
        if not self.connected:
            raise ValueError('expected handshake with matching case snapshot')
        if kind == 'heartbeat':
            return False
        if kind == 'target_failed':
            code = msg['code']
            if TARGET_FAILURE_PHASE.get(code) != self.phase:
                raise ValueError('invalid target failure phase')
            self.target_failure = code
            self.stop('target failed: '+code)
        elif kind=='gate' and self.phase in ('nav','settle') and self.watch:
            if actual!=STOP or self.demand!=STOP:
                raise ValueError('gate change requires a complete stop')
            if not self.watch.pending or self.stamp-self.watch.pending['stamp_ns']>250000000:
                raise ValueError('expired gate request')
            self.watch.accept(msg['index'],self.phase)
            self.slope,self.turn = self.watch.case.entry_slope,self.watch.case.turn
        elif kind == 'abort':
            self.stop(f"ROS requested lock stop: {msg['reason']}")
        elif kind == 'reset' and self.phase == 'idle' and not self.queued and actual == STOP:
            if self.defer_reset:
                self.queued = True
                return False
            self._phase('ready')
            return True
        elif kind == 'advance':
            if (self.phase != 'done' or actual != STOP or self.demand != STOP or ack < self.phase_stamp
                    or type(msg['visit']) is not int or msg['visit'] != self.visit + 1
                    or msg['visit'] >= self.visits):
                raise ValueError('invalid patrol handoff')
            self.visit += 1
            self._phase('ready')
        elif kind == 'phase' and self.transitions.get(self.phase) == msg['phase']:
            if msg['phase'] in ('fine','insert','settle','exit','turn','depart','done') and actual != STOP:
                raise ValueError('phase transfer requires exact stopped state')
            self._phase(msg['phase'])
        elif kind in ('refuge','resumed') and self.phase=='nav' and actual==STOP:
            token = msg['token']
            if type(token) is not int or not 0<token<=self.stamp or (kind=='resumed' and token!=self.refuge):
                raise ValueError('invalid pullout handshake')
            setattr(self,kind,token)
        elif kind == 'drive' and self.phase in CONTROL_PHASES and msg['phase'] == self.phase:
            source = msg['source_ns']
            if (type(source) is not int or source < max(self.phase_stamp, self.last_source_ns)
                    or source > ack or self.stamp - source > COMMAND_TIMEOUT * NANO
                    or ack < self.last_drive_ack):
                raise ValueError('expired or replayed drive command')
            demand = self.model.twist(msg['twist'], fine=self.phase != 'nav')
            check_travel(self.travel_policy, self.phase, demand)
            if self.phase == 'turn' and (demand.speed or demand.w*self.turn < 0 or abs(demand.w)>.3):
                raise ValueError('invalid exit rotation')
            slope = 0. if self.phase == 'depart' else self.slope
            if self.phase in ('insert','exit','depart') and (abs(demand.vy-demand.v*slope)>1e-10 or demand.w or
                    demand.v*(1 if self.phase=='insert' else -1)<0):
                raise ValueError('invalid straight bay motion')
            if source == self.command_stamp:
                if demand == STOP:
                    self.demand = STOP
                elif demand != self.demand:
                    raise ValueError('conflicting repeated drive command')
                return False  # A repeated source never extends the wall-clock lease.
            if 'sent_wall_ns' in msg:
                sent = msg['sent_wall_ns']
                if type(sent) is not int or not 0 < sent <= (wall + .05) * NANO:
                    raise ValueError('invalid drive send time')
                if wall - sent / NANO > self.command_timeout:
                    raise ValueError('expired drive in transport')
            self.demand = demand
            self.command_stamp = source
            self.command_wall = wall
            self.last_source_ns, self.last_drive_ack = source, ack
        else:
            raise ValueError(f'illegal transition or command source in {self.phase}: {kind}')
        return False

    def _phase(self, phase):
        self.phase, self.phase_stamp = phase, self.stamp
        self.command_stamp, self.last_source_ns, self.last_drive_ack = None, 0, 0
        self.demand = STOP

    def release(self):
        if not self.queued or self.phase != 'idle' or self.fault:
            raise ValueError('reset not queued')
        self.queued = False
        self._phase('ready')

    @property
    def command_timeout(self):
        return 2.0 if self.low_rtf and self.phase == 'nav' else COMMAND_TIMEOUT

    def target(self, wall):
        if self.connected and (self.queued or self.phase not in ('idle', 'done', 'fault') or
                               (self.phase == 'done' and self.visit + 1 < self.visits)):
            if wall - self.ack_wall > self.feedback_timeout or self.stamp - self.ack > self.feedback_timeout * NANO:
                self.stop('vehicle feedback acknowledgement lost')
        if self.phase in CONTROL_PHASES:
            if self.command_stamp is None:
                if (self.stamp - self.phase_stamp) / NANO > 2.0:
                    self.stop('initial drive command missing')
            elif (wall - self.command_wall > self.command_timeout
                    or self.stamp - self.command_stamp > (.15 if self.low_rtf else COMMAND_TIMEOUT) * NANO):
                self.stop('drive command expired')
        return self.demand


def validate_sample(sample, model, travel_policy=None):
    if not isinstance(sample, dict) or sample.get('kind') != 'sample' or sample.get('model') != model.name:
        raise ValueError('expected a vehicle feedback sample')
    for key in ('seq', 'stamp_ns', 'phase_stamp_ns', 'collision_count'):
        if type(sample[key]) is not int or sample[key] < 0:
            raise ValueError(f'invalid sample {key}')
    if 'caster_angles' in sample:
        from vehicle_core.casters import layout
        angles = sample['caster_angles']
        if not (isinstance(angles,list) and len(angles)==len(layout(model)) and
                all(isinstance(row,(list,tuple)) and len(row)==2 and
                    all(type(v) in (float,int) and isfinite(v) for v in row) for row in angles)):
            raise ValueError('invalid passive wheel feedback')
    wheel_count = len(model.wheels)
    for key, size in (('xyz', 3), ('xyzw', 4), ('drive_vxyw', 3), ('measured_vxyw', 3),
                      ('wheel_rad_s', wheel_count), ('wheel_position_rad', wheel_count),
                      ('steer_rad', wheel_count), ('steer_rad_s', wheel_count), ('demand_vxyw', 3)):
        values = sample[key]
        if not isinstance(values, list) or len(values) != size or not all(
            type(v) in (float, int) and isfinite(v) for v in values
        ):
            raise ValueError(f'invalid sample {key}')
    if abs(sum(q * q for q in sample['xyzw']) - 1) > 1e-5 or sample['phase'] not in (
        'idle', 'ready', 'nav', 'nav_stop', 'fine', 'insert', 'settle', 'exit', 'turn', 'depart', 'done', 'fault'
    ):
        raise ValueError('invalid feedback orientation or ownership phase')
    if sample['coverage_ok'] is not True or sample['fault'] or sample['collision_count']:
        raise ValueError(f"vehicle did not return healthy feedback: {sample['fault'] or 'coverage or collision'}")
    drive = Twist.from_vector(sample['drive_vxyw'])
    demand = Twist.from_vector(sample['demand_vxyw'])
    check_travel(travel_policy, sample['phase'], demand)
    check_travel(travel_policy, sample['phase'], drive)
    limited = model.twist(demand.components(), fine=sample['phase'] in ('fine','insert','exit','turn','depart'))
    if max(abs(a-b) for a,b in zip(demand.vector, limited.vector, strict=True)) > 1e-7:
        raise ValueError('recorded command exceeds configured limits')
    if 'physical' in sample:
        from vehicle_core.joint_drive import validate_feedback
        validate_feedback(sample,model)
        data = sample['physical']
        sample = dict(sample, wheel_rad_s=data['target_rates'], steer_rad=data['target_angles'],
                      steer_rad_s=data['target_steer_rates'])
    rates, angles = sample['wheel_rad_s'], sample['steer_rad']
    allowed = model.twist(drive.components(), fine=sample['phase'] in ('fine','insert','exit','turn','depart'))
    if max(abs(a - b) for a, b in zip(allowed.vector, drive.vector, strict=True)) > 1e-7:
        raise ValueError('executed body twist is outside configured limits')
    for wheel, rate, angle, steer_rate in zip(model.wheels, rates, angles, sample['steer_rad_s'], strict=True):
        if (abs(rate) > wheel.max_rad_s + 1e-7 or not wheel.steer_min - 1e-7 <= angle <= wheel.steer_max + 1e-7
                or abs(steer_rate) > wheel.steer_rate + 1e-7):
            raise ValueError(f'executed wheel feedback exceeds its limits: {wheel.name}')
    if sample['actuation'] not in ('tracking', 'stopped', 'aligning', 'braking_for_steer', 'unreachable'):
        raise ValueError('unknown actuation state')
    if sample['actuation'] in ('stopped', 'aligning', 'unreachable') and drive != STOP:
        raise ValueError('nonzero body speed without executable wheel alignment')
    if model.steering:
        for wheel, rate, steer, (vx, vy) in zip(model.wheels, rates, angles, contacts(model, drive), strict=True):
            speed, yaw = wheel.radius * rate * wheel.motor_sign, wheel.yaw + steer
            if hypot(vx - speed * cos(yaw), vy - speed * sin(yaw)) > 1e-7:
                raise ValueError(f'body feedback is infeasible at steering angle of {wheel.name}')
    elif (not model.holonomic and drive.vy) or any(abs(rate - expected) > 1e-7 for rate, expected in zip(
            rates, model.wheel_rates(drive), strict=True)):
        raise ValueError('fixed-wheel speeds do not match executed body feedback')
