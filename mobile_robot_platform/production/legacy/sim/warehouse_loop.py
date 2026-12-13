"""Isaac Sim standalone, one synchronous local ROS peer, no ROS Python ABI dependency."""
import argparse
import json
import math
import socket
import time
from dataclasses import asdict

from core.config import load_manifest
from core.kinematics import Kinematics
from core.models import Pose2D
from studio.drive import _advance
from warehouse.verify import inspect_scene

ZERO = (0., 0., 0.)


def scan(pose, boxes):
    """Ideal horizontal 360 degree range sensor through the USD collision boxes."""
    ranges = []
    for i in range(720):
        angle = pose.yaw_rad - math.pi + i * math.tau / 720
        dx, dy = math.cos(angle), math.sin(angle)
        dx = dx if abs(dx) > 1e-12 else 1e-12
        dy = dy if abs(dy) > 1e-12 else 1e-12
        nearest = 12.
        for a, b, c, d in boxes:
            x0, x1 = (a-pose.x_m)/dx, (c-pose.x_m)/dx
            y0, y1 = (b-pose.y_m)/dy, (d-pose.y_m)/dy
            near = max(min(x0, x1), min(y0, y1), 0.)
            if near <= min(max(x0, x1), max(y0, y1)):
                nearest = min(nearest, near)
        ranges.append(nearest)
    return ranges


def serve(app, cfg, model, server):
    from isaacsim.core.api import World
    from pxr import UsdGeom, Usd, Sdf
    from sim.vehicle_usd import build_stage, _name

    v, dt = cfg.vehicle, cfg.profile.dt_s
    solver = Kinematics(v, cfg.limits)
    rects, _, _ = inspect_scene(cfg.scene)
    names = list(rects)
    walls = [[(a,b), (c,b), (c,d), (a,d)] for a,b,c,d in rects.values()]
    box = v.footprint(navigation=v.source == "carter")
    world = World(stage_units_in_meters=1., physics_dt=dt, rendering_dt=dt)
    stage = world.stage
    stage.DefinePrim("/Warehouse").GetReferences().AddReference(str(cfg.scene.usd))
    robot = build_stage(v)
    path = Sdf.Path("/base_link")
    Sdf.CopySpec(robot.GetRootLayer(), path, stage.GetRootLayer(), path)
    if stage.GetCompositionErrors():
        raise RuntimeError(str(stage.GetCompositionErrors()))
    base = UsdGeom.Xformable(stage.GetPrimAtPath(path))
    translate = base.AddTranslateOp()
    rotate = base.AddRotateZOp(UsdGeom.XformOp.PrecisionDouble)
    z = cfg.scene.ground_z_m + v.envelope.height_m/2 - v.center_z_m

    def write(p):
        translate.Set((p.x_m, p.y_m, z))
        rotate.Set(math.degrees(p.yaw_rad))

    def read():
        m = base.ComputeLocalToWorldTransform(Usd.TimeCode.Default())
        x, y, _ = m.ExtractTranslation()
        return Pose2D(x, y, math.atan2(m[0][1], m[0][0]))

    start = cfg.mission.start.base_pose
    if _advance(start, ZERO, 0., box, walls)[1] <= 0:
        raise RuntimeError("Start occupied")
    write(start)
    world.reset()
    print("Waiting for mrp_nav on 127.0.0.1:47651", flush=True)
    conn, _ = server.accept()
    held, hold_until = ZERO, 0
    epoch, seq, previous, collision = 0, 0, None, None
    angles = [0.] * len(v.wheels)
    stream = conn.makefile("rb")
    conn.settimeout(5.)
    while app.is_running():
        begin = time.monotonic()
        line = stream.readline(4096)
        if not line:
            raise ConnectionError("ROS peer disconnected, stepping suspended")
        req = json.loads(line)
        if req["model"] != model or req["seq"] != seq:
            raise RuntimeError("Wrong vehicle or out-of-order command")
        reset = req["epoch"] != epoch
        if reset:
            if req["epoch"] != epoch+1 or req["enabled"]:
                raise RuntimeError("Invalid reset")
            epoch, previous, collision = req["epoch"], None, None
            angles = [0.] * len(v.wheels)
            write(start)
        before = read()
        cmd = tuple(req["cmd"]) if req["enabled"] and not collision else ZERO
        applied = cmd
        if v.drive == "dual_steer":
            # Hold the steering direction only while new commands agree.
            # Project the latest speed onto it, never extend a stop or reversal.
            norm = sum(x*x for x in held)
            dot = sum(x*y for x,y in zip(held, cmd))
            if (any(cmd) and dot > 0 and dot*dot > .96*norm*sum(x*x for x in cmd)
                    and (seq < hold_until or previous.status == "steering")):
                applied = tuple(x*dot/norm for x in held)
            else:
                held, hold_until = cmd, seq+round(.18/dt)
        step = solver.step(applied, dt, previous)
        if step.status == "steering":
            hold_until = seq+round(.18/dt)
        target, gap, index = _advance(before, step.actual, dt, box, walls)
        if gap <= 0:
            collision = collision or dict(obstacle=names[index], seq=seq+1,
                                           base=asdict(target), kind="swept")
            step = solver.step(ZERO, dt)
            target = before
        previous = step
        if v.source == "parametric":
            for i, wheel in enumerate(v.wheels):
                prefix = "/base_link/wheels/" + _name(wheel.id)
                angles[i] += step.wheel_radps[i]*dt*wheel.drive_sign
                stage.GetPrimAtPath(prefix+"/rotor").GetAttribute(
                    "xformOp:rotateY").Set(math.degrees(angles[i]))
                if wheel.steer_joint:
                    yaw = wheel.yaw_rad + wheel.steer_sign*(step.steer_rad[i]-wheel.steer_zero_rad)
                    stage.GetPrimAtPath(prefix).GetAttribute("xformOp:rotateZ").Set(math.degrees(yaw))
        write(target)
        tick = world.current_time_step_index
        world.step(render=True)
        if world.current_time_step_index != tick+1:
            raise RuntimeError("Isaac time stalled or skipped")
        actual = read()
        delta = before.inverse().compose(actual)
        seq += 1
        state = dict(seq=seq, epoch=epoch, ns=round(world.current_time*1e9),
                     pose=[actual.x_m, actual.y_m, actual.yaw_rad],
                     velocity=[delta.x_m/dt, delta.y_m/dt, delta.yaw_rad/dt],
                     collision=collision, cmd=cmd, applied=applied,
                     step=asdict(step), enabled=req["enabled"])
        if seq % 6 == 0:
            state["scan"] = scan(actual, rects.values())
        conn.sendall((json.dumps(state, allow_nan=False)+"\n").encode())
        time.sleep(max(0., dt-(time.monotonic()-begin)))


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("model", choices=["diff", "carter", "mecanum", "omni4", "dual_steer"])
    args = parser.parse_args()
    config = load_manifest(f"config/warehouse_01/{args.model}.json")
    from isaacsim import SimulationApp
    application = SimulationApp({"headless": True})
    try:
        with socket.create_server(("127.0.0.1", 47651)) as server:
            serve(application, config, args.model, server)
    finally:
        application.close()
