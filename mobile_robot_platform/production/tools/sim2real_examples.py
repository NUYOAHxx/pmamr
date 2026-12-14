"""Reproduce the numerical examples in SIM_TO_REAL.md without Kit or ROS."""
from math import cos, degrees, radians, sin

from vehicle_core.drive import Actuation, increment, motion_step
from vehicle_core.model import MODEL, MODELS, Pose, STOP, Twist


def response(model, command):
    pose = model.base(Pose(0., 0., 0.))
    state = Actuation.stopped(model)
    first = None
    for i in range(360):
        pose, state, _ = motion_step(model, pose, state, command if i < 240 else STOP, 1/60)
        if first is None and state.twist != STOP:
            first = i + 1
    assert state.twist == STOP
    end = model.center(pose)
    return first, round(end.x, 4), round(end.y, 4)


def main():
    print('Default models only. Step index starts at 1. Distances in metres.')
    for name, model in MODELS.items():
        _, left, _, right = model.envelope
        forward = response(model, Twist(.4, 0.))
        side = response(model, Twist(0., 0., .4)) if model.holonomic else 'unsupported'
        print(name, f'width_mm={(right-left)*1000:.2f}', 'forward', forward, 'lateral', side)
    # Treat a wheel radius error as the same relative change in rim speed.
    rates = MODEL.wheel_rates(Twist(.4, 0.))
    actual = MODEL.forward_map([rates[0], rates[1]*1.005], [0., 0.])
    end = MODEL.center(increment(MODEL.base(Pose(0., 0., 0.)), actual, 5.))
    print(f'right +0.5%: x_error_mm={(end.x-2)*1000:.2f}, y_error_mm={end.y*1000:.2f}, '
          f'yaw_deg={degrees(end.yaw):.3f}')
    a, b, angle = MODEL.length*500, MODEL.width*500, radians(3)
    print(f'3 deg: front_mm={a*cos(angle)+b*sin(angle)-a:.2f}, '
          f'side_mm={b*cos(angle)+a*sin(angle)-b:.2f}')
    print(f'100 ms at fine speed: {MODEL.fine_speed*.1*1000:.2f} mm')


if __name__ == '__main__':
    main()
