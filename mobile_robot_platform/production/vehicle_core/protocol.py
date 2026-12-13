"""Local ROS/Kit transport and single-trial, fail-closed command ownership."""
import json
from math import cos, hypot, isfinite, sin

from vehicle_core.course import COMMAND_TIMEOUT, FEEDBACK_TIMEOUT
from vehicle_core.drive import contacts
from vehicle_core.model import MODEL, STOP, Twist


NANO = 1_000_000_000
CONTROL_PHASES = ('nav', 'fine')
NEXT_PHASE = {'ready': 'nav', 'nav': 'nav_stop', 'nav_stop': 'fine', 'fine': 'settle', 'settle': 'done'}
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


class Ownership:
    def __init__(self, case_digest, model=MODEL):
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

    def stop(self, reason):
        if self.fault is None:
            self.fault = str(reason)
            self.phase = 'fault'
        self.demand = STOP

    def check_clock(self, stamp, wall):
        if type(stamp) is not int or stamp < 0:
            self.stop('invalid simulation clock')
        elif self.stamp is None or stamp > self.stamp:
            if self.stamp is not None and (stamp - self.stamp) / NANO > 0.05:
                self.stop('simulation clock skipped the integration interval')
            dt = (stamp - self.stamp) / NANO if self.stamp is not None else 0.0
            self.stamp, self.stamp_wall = stamp, wall
            return dt
        elif stamp < self.stamp:
            self.stop('simulation clock moved backwards')
        elif wall - self.stamp_wall > FEEDBACK_TIMEOUT:
            self.stop('simulation clock stalled')
        return 0.0

    def receive(self, msg, wall, actual):
        if self.fault:
            return False
        try:
            return self._receive(msg, wall, actual)
        except (KeyError, TypeError, ValueError) as exc:
            self.stop(f'command rejected: {exc}')
            return False

    def _receive(self, msg, wall, actual):
        if not isinstance(msg, dict):
            raise ValueError('non-object control message')
        seq, ack, kind = msg['seq'], msg['ack_ns'], msg['kind']
        if type(seq) is not int or seq != self.seq + 1:
            raise ValueError('control sequence mismatch')
        if type(ack) is not int or not (self.ack <= ack <= self.stamp) or self.stamp - ack > FEEDBACK_TIMEOUT * NANO:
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
        if kind == 'abort':
            self.stop(f"ROS requested lock stop: {msg['reason']}")
        elif kind == 'reset' and self.phase == 'idle' and actual == STOP:
            self._phase('ready')
            return True
        elif kind == 'phase' and NEXT_PHASE.get(self.phase) == msg['phase']:
            if msg['phase'] in ('fine', 'done') and actual != STOP:
                raise ValueError('phase transfer requires exact stopped state')
            self._phase(msg['phase'])
        elif kind == 'drive' and self.phase in CONTROL_PHASES and msg['phase'] == self.phase:
            source = msg['source_ns']
            if (type(source) is not int or source < max(self.phase_stamp, self.last_source_ns)
                    or source > ack or self.stamp - source > COMMAND_TIMEOUT * NANO
                    or ack < self.last_drive_ack):
                raise ValueError('expired or replayed drive command')
            self.demand = self.model.twist(msg['twist'], fine=self.phase == 'fine')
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

    def target(self, wall):
        if self.connected and self.phase not in ('idle', 'done', 'fault'):
            if wall - self.ack_wall > FEEDBACK_TIMEOUT or self.stamp - self.ack > FEEDBACK_TIMEOUT * NANO:
                self.stop('vehicle feedback acknowledgement lost')
        if self.phase in CONTROL_PHASES:
            if self.command_stamp is None:
                if (self.stamp - self.phase_stamp) / NANO > 2.0:
                    self.stop('initial drive command missing')
            elif (wall - self.command_wall > COMMAND_TIMEOUT
                    or self.stamp - self.command_stamp > COMMAND_TIMEOUT * NANO):
                self.stop('drive command expired')
        return self.demand


def validate_sample(sample, model):
    if not isinstance(sample, dict) or sample.get('kind') != 'sample' or sample.get('model') != model.name:
        raise ValueError('expected a vehicle feedback sample')
    for key in ('seq', 'stamp_ns', 'phase_stamp_ns', 'collision_count'):
        if type(sample[key]) is not int or sample[key] < 0:
            raise ValueError(f'invalid sample {key}')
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
        'idle', 'ready', 'nav', 'nav_stop', 'fine', 'settle', 'done', 'fault'
    ):
        raise ValueError('invalid feedback orientation or ownership phase')
    if sample['coverage_ok'] is not True or sample['fault'] or sample['collision_count']:
        raise ValueError(f"vehicle did not return healthy feedback: {sample['fault'] or 'coverage or collision'}")
    drive = Twist.from_vector(sample['drive_vxyw'])
    rates, angles = sample['wheel_rad_s'], sample['steer_rad']
    allowed = model.twist(drive.components(), fine=sample['phase'] == 'fine')
    if max(abs(a - b) for a, b in zip(allowed.vector, drive.vector)) > 1e-7:
        raise ValueError('executed body twist is outside configured limits')
    for wheel, rate, angle, steer_rate in zip(model.wheels, rates, angles, sample['steer_rad_s']):
        if (abs(rate) > wheel.max_rad_s + 1e-7 or not wheel.steer_min - 1e-7 <= angle <= wheel.steer_max + 1e-7
                or abs(steer_rate) > wheel.steer_rate + 1e-7):
            raise ValueError(f'executed wheel feedback exceeds its limits: {wheel.name}')
    if sample['actuation'] not in ('tracking', 'stopped', 'aligning', 'braking_for_steer', 'unreachable'):
        raise ValueError('unknown actuation state')
    if sample['actuation'] in ('stopped', 'aligning', 'unreachable') and drive != STOP:
        raise ValueError('nonzero body speed without executable wheel alignment')
    if model.steering:
        for wheel, rate, steer, (vx, vy) in zip(model.wheels, rates, angles, contacts(model, drive)):
            speed, yaw = wheel.radius * rate * wheel.motor_sign, wheel.yaw + steer
            if hypot(vx - speed * cos(yaw), vy - speed * sin(yaw)) > 1e-7:
                raise ValueError(f'body feedback is infeasible at steering angle of {wheel.name}')
    elif (not model.holonomic and drive.vy) or any(abs(rate - expected) > 1e-7 for rate, expected in zip(
            rates, model.wheel_rates(drive))):
        raise ValueError('fixed-wheel speeds do not match executed body feedback')
