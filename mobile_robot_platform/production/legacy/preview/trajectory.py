"""Synthetic manoeuvres driven solely by the shared wheel solver."""
from math import ceil, degrees, dist, hypot, pi

from core.kinematics import Kinematics
from core.models import Config, Pose2D
from .geometry import clearance, summarize, swept_segment, transform


def _commands(motion, drive):
    stop = ("制动", 1., (0., 0., 0.))
    straight = ("前进", 2., (.4, 0., 0.))
    lateral = ("横移", 2., (0., .2, 0.))
    spin = ("原地转向", 3., (0., 0., pi/4))
    if motion == "demo":
        yield straight
        yield stop
        yield spin
        yield stop
        if drive != "diff":
            yield lateral
            yield stop
        yield "倒退", 1., (-.2, 0., 0.)
    else:
        yield {"straight": straight, "spin": spin, "lateral": lateral}[motion]
    yield stop


def _xyz(pose):
    return pose.x_m, pose.y_m, pose.yaw_rad


def simulate(config: Config, aisle_m=1.2, motion="demo"):
    """Return JSON-ready samples in an aisle anchored at the initial center."""
    vehicle = config.vehicle
    solver = Kinematics(vehicle, config.limits)
    dt = config.profile.dt_s
    box = vehicle.footprint()
    radius = max(hypot(*point) for point in box)
    base = vehicle.base_T_center.inverse()
    frames = []

    def record(phase, twist, step):
        body = transform(_xyz(base), box)
        vx, vy, omega = step.actual
        sweep = swept_segment(frames[-1]["body"], body, hypot(vx, vy)*dt,
                              omega*dt, radius) if frames else body
        angles = tuple(w.steer_sign*(angle-w.steer_zero_rad)
                       for w, angle in zip(vehicle.wheels, step.steer_rad))
        frames.append(dict(t_s=len(frames)*dt, phase=phase, command=twist,
                           actual=step.actual, status=step.status, base=_xyz(base),
                           center=_xyz(base.compose(vehicle.base_T_center)), body=body,
                           sweep=sweep, wheel_radps=step.wheel_radps, joint_rad=step.steer_rad,
                           steer_rad=angles or (0.,)*len(vehicle.wheels),
                           **clearance(body, aisle_m)))

    zero = (0., 0., 0.)
    previous = solver.step(zero, dt)
    record("起点", zero, previous)
    for phase, duration, twist in _commands(motion, vehicle.drive):
        count = ceil(duration/dt)
        if len(frames) + count > 100000:
            raise ValueError("preview exceeds 100000 samples")
        for _ in range(count):
            previous = solver.step(twist, dt, previous)
            vx, vy, omega = previous.actual
            base = base.compose(Pose2D(vx*dt, vy*dt, omega*dt))
            record(phase, twist, previous)

    size = vehicle.envelope
    wheels = [dict(id=w.id, xy_m=w.xyz_m[:2], yaw_rad=w.yaw_rad,
                   diameter_m=w.diameter_m, width_m=w.width_m) for w in vehicle.wheels]
    summary = summarize(frames, aisle_m)
    summary.update(
        center_path_m=sum(dist(a["center"][:2], b["center"][:2])
                          for a, b in zip(frames, frames[1:])),
        turn_deg=degrees(sum(abs(f["actual"][2])*dt for f in frames)),
        steering_s=sum(f["status"] == "steering" for f in frames)*dt,
        final_center=frames[-1]["center"],
    )
    return dict(scene="synthetic_aisle", motion=motion, drive=vehicle.drive,
                run_id=config.run_id, dt_s=dt, aisle_m=aisle_m,
                size_mm=[1000*v for v in (size.length_m, size.width_m, size.height_m)],
                wheels=wheels, frames=frames, summary=summary)
