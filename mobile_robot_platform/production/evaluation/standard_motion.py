"""Headless control checks. These are not PhysX results or navigation verdicts."""
import json
from math import hypot
from vehicle_core.drive import Actuation, motion_step, measured_drive, PrecisionApproach
from vehicle_core.model import MODELS, Pose, Twist, STOP, wrap, load_model
from vehicle_core.mechanics import selection
from vehicle_core.course import require, DT
from evaluation.verify import POSITION_LIMIT_M, YAW_LIMIT_RAD


def exercise(model, demand):
    pose = Pose(0,0,0)
    state = Actuation.stopped(model)
    reached = False
    for step in range(600):
        target = demand if step<420 else STOP
        pose,state,_ = motion_step(model,pose,state,target,DT)
        observed = measured_drive(model,state.rates,state.steers)
        require(max(abs(a-b) for a,b in zip(state.twist.vector,observed.vector, strict=True))<1e-6,'轮速反算不一致')
        require(all(abs(rate)<=wheel.max_rad_s+1e-7 for rate,wheel in zip(state.rates,model.wheels, strict=True)),'轮速超限')
        if step==419:
            reached = max(abs(a-b) for a,b in zip(observed.vector,demand.vector, strict=True))<1e-6
    require(reached and state.twist==STOP and not any(state.rates),'未达到要求速度或无法停稳')


def docking(model):
    pose, goal = Pose(0,0,0), Pose(.08,0,0)
    approach = PrecisionApproach(model,goal,gate=False,station=True)
    state = Actuation.stopped(model)
    for _ in range(900):
        target,done = approach.command(pose,state.twist)
        if done:
            break
        pose,state,_ = motion_step(model,pose,state,target,DT)
    a,b = model.center(pose),model.center(goal)
    require(done and state.twist==STOP and hypot(a.x-b.x,a.y-b.y)<=POSITION_LIMIT_M and
            abs(wrap(a.yaw-b.yaw))<=YAW_LIMIT_RAD,'精停未通过')


def run():
    rows = []
    for name in MODELS:
        model = load_model(selection(name,[840,510,612],.8))
        commands = dict(forward=Twist(.25),reverse=Twist(-.15),turn=Twist(.18,.2),spin=Twist(0,.3))
        if model.holonomic:
            commands.update(lateral=Twist(vy=.15),diagonal=Twist(.15,vy=-.1))
        for key,target in [*commands.items(),('dock',None)]:
            try:
                docking(model) if target is None else exercise(model,target)
                rows.append(dict(model=name,action=key,passed=True))
            except ValueError as exc:
                rows.append(dict(model=name,action=key,passed=False,reason=str(exc)))
    return dict(passed=all(row['passed'] for row in rows),checks=rows)


if __name__=='__main__':
    result = run()
    print(json.dumps(result,ensure_ascii=False))
    raise SystemExit(int(not result['passed']))
