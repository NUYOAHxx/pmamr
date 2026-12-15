"""Extra stopping corridor for the independent precision controller."""
from vehicle_core.drive import motion_step
from vehicle_core.model import STOP
from vehicle_core.traffic import check_sweeps


def guard_braking(channels, parked, gap, blocked):
    # The real next tick has already been checked. Predict braking from its
    # endpoint, including the swept corners of a rotating offset chassis.
    active = {k for k,c in channels.items() if c.control.phase in ('fine','insert','settle','exit','turn','depart')
              and c.next_state.twist != STOP}
    if not active:
        return
    states = {k:(c.candidate,c.next_state) for k,c in channels.items()}
    dt = min(.02,min(getattr(c,'dt',1/60) for c in channels.values()))
    for _ in range(min(1000,int(5/dt)+1)):
        moves = dict(parked)
        for k,c in channels.items():
            pose,state = states[k]
            dest,new,travel = motion_step(c.model,pose,state,STOP,dt)
            moves[k] = c.model.envelope_pose(pose),travel
            states[k] = dest,new
            if k in active and travel:
                hits = c.scene.chassis_hits(pose,travel)
                if hits:
                    c.record_block('fine_braking_static',hits)
                    raise ValueError(f'{k} precision braking sweep blocked: {hits}')
        for k in sorted(active):
            for other in moves:
                if k == other or (other in active and other < k):
                    continue
                check_sweeps({k:moves[k],other:moves[other]},gap,blocked)
        if all(states[k][1].twist == STOP for k in active):
            return
    raise ValueError('precision braking horizon exhausted')
