"""Offline planar motion diagnostics. Run python -m evaluation.odometry RUN/raw_gt.jsonl."""
import argparse
import json
from math import hypot, isfinite
from pathlib import Path

from vehicle_core.course import require
from vehicle_core.drive import increment
from vehicle_core.model import Pose, Twist
from vehicle_core.protocol import NANO


def _vector(row, key, length):
    values = row.get(key)
    require(isinstance(values, (list, tuple)) and values and (length is None or len(values) == length)
            and all(type(v) in (int, float) and isfinite(v) for v in values), f'invalid {key}')
    return values


def diagnostics(samples):
    """Integrate measured interval twists, excluding transitions across simulator resets."""
    previous = None
    wheel_angles = None
    pose = Pose(0., 0., 0.)
    duration = distance = peak_yaw = peak_accel = 0.
    intervals = 0
    for row in samples:
        stamp = row.get('stamp_ns')
        require(type(stamp) is int and stamp >= 0 and type(row.get('reset', False)) is bool,
                'invalid stamp_ns or reset')
        twist = Twist.from_vector(_vector(row, 'measured_vxyw', 3))
        wheels = _vector(row, 'wheel_rad_s', None if wheel_angles is None else len(wheel_angles))
        if wheel_angles is None:
            wheel_angles = [0.] * len(wheels)
        if previous is not None:
            last_stamp, last, last_wheels = previous
            require(stamp > last_stamp, 'stamp_ns must increase')
            if not row.get('reset'):
                dt = (stamp - last_stamp) / NANO
                duration += dt
                intervals += 1
                distance += twist.speed * dt
                pose = increment(pose, twist, dt)
                peak_yaw = max(peak_yaw, abs(last.w), abs(twist.w))
                # In a rotating body frame a = dv/dt + omega cross v.
                w = (last.w + twist.w) / 2
                ax = (twist.v - last.v) / dt - w * (last.vy + twist.vy) / 2
                ay = (twist.vy - last.vy) / dt + w * (last.v + twist.v) / 2
                peak_accel = max(peak_accel, hypot(ax, ay))
                for i, rate in enumerate(wheels):
                    wheel_angles[i] += (last_wheels[i] + rate) * dt / 2
        previous = stamp, twist, wheels
    require(intervals > 0, 'need at least one continuous raw_gt interval')
    return dict(source='raw_gt.jsonl: stamp_ns, measured_vxyw, wheel_rad_s',
                intervals=intervals, duration_s=duration,
                odometry=dict(method='integrated measured body twist, reset jumps excluded',
                              path_m=distance, relative_xy_yaw=[pose.x, pose.y, pose.yaw],
                              wheel_rotation_rad=wheel_angles),
                imu_proxy=dict(source='planar pose-derived rates and finite differences, no IMU sensor or noise',
                               peak_abs_yaw_rate_rad_s=peak_yaw, peak_acceleration_xy_m_s2=peak_accel))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('raw_gt', type=Path)
    with parser.parse_args().raw_gt.open(encoding='utf-8') as stream:
        print(json.dumps(diagnostics(json.loads(line) for line in stream), indent=2, allow_nan=False))


if __name__ == '__main__':
    main()
