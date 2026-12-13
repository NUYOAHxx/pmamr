"""Offline planar evidence checks. No simulator control or formal certification."""
from dataclasses import dataclass
from math import atan2, cos, degrees, hypot, isfinite, radians, sin
from typing import Optional, Tuple

from .models import Pose2D


@dataclass(frozen=True)
class Trial:
    run_id: str
    goal_id: str
    trial_id: str
    epoch: int
    request_id: str


@dataclass(frozen=True)
class Reset:
    trial: Trial
    requested_s: float
    applied_s: float
    acknowledged_s: float
    map_base: Pose2D
    stopped: bool
    tf_ready: bool
    costmap_cleared: bool
    sensors_fresh: bool
    start_free: bool


@dataclass(frozen=True)
class Sample:
    trial: Trial
    seq: int
    time_s: float
    world_base: Pose2D
    center_speed_mps: float
    yaw_rate_radps: float
    zero_command: bool
    # None means missing coverage. An empty tuple means checked and clear.
    hits: Optional[Tuple[str, ...]]
    pose_write: Optional[bool]


def error(actual, target):
    delta = actual.yaw_rad - target.yaw_rad
    return (1000*hypot(actual.x_m-target.x_m, actual.y_m-target.y_m),
            degrees(abs(atan2(sin(delta), cos(delta)))))


def finite(*numbers):
    return all(type(v) in (float,int) and isfinite(v) for v in numbers)


def pose_ok(pose):
    return isinstance(pose, Pose2D) and finite(pose.x_m, pose.y_m, pose.yaw_rad)


def review(cfg, trial, reset, samples, *, goal_sent_s, navigation_ok):
    """Review a completed trace from a fresh reset GT frame to trial end.

    Callers supply raw world-frame base poses, calibrated planar transforms
    and non-support collision IDs from both contact and sweep checks.
    """
    p = cfg.profile
    invalid, failures, window = set(), set(), []
    active, events = set(), 0
    def result(reading=None):
        status = 'invalid' if invalid else 'failed' if failures else 'passed'
        return dict(dataset=cfg.dataset, scope='offline_planar', status=status,
                    invalid=sorted(invalid), failures=sorted(failures),
                    contact_starts=events, reading=reading)

    target = next((g for g in cfg.mission.goals if g.id == trial.goal_id), None)
    if (target is None or trial.run_id != cfg.run_id or reset.trial != trial
            or type(trial.epoch) is not int or trial.epoch < 1
            or not trial.request_id or not trial.trial_id):
        invalid.add('IDENTITY')
        return result()
    if (not finite(reset.requested_s,reset.applied_s,reset.acknowledged_s,goal_sent_s)
            or not 0 <= reset.requested_s <= reset.applied_s <= reset.acknowledged_s < goal_sent_s
            or reset.acknowledged_s-reset.requested_s > p.reset_timeout_s
            or not all(x is True for x in (reset.stopped,reset.tf_ready,reset.costmap_cleared,
                                           reset.sensors_fresh,reset.start_free))):
        invalid.add('RESET')
        return result()

    def start_ok(pose):
        if not pose_ok(pose):
            return False
        mm, deg = error(pose,cfg.mission.start.base_pose)
        return mm <= p.reset_tolerance_m*1000 and deg <= degrees(p.reset_yaw_rad)

    if not start_ok(reset.map_base):
        invalid.add('RESET')
    if not samples:
        invalid.add('GT_MISSING')
        return result()
    if navigation_ok is False:
        failures.add('NAV')
    elif navigation_ok is not True:
        invalid.add('NAV_MISSING')
    prev = None
    fresh = False
    map_world = cfg.scene.world_T_map.inverse()
    for s in samples:
        if s.trial != trial:
            invalid.add('IDENTITY')
            continue
        if (not finite(s.time_s,s.center_speed_mps,s.yaw_rate_radps) or s.center_speed_mps<0
                or not pose_ok(s.world_base) or type(s.seq) is not int or s.seq<0
                or type(s.zero_command) is not bool):
            invalid.add('GT_INVALID')
            continue
        base = map_world.compose(s.world_base)
        center = base.compose(cfg.vehicle.base_T_center)
        still = (s.zero_command and s.center_speed_mps <= p.settle_mps
                 and abs(s.yaw_rate_radps) <= p.settle_radps)
        if prev is None:
            if not reset.applied_s < s.time_s < goal_sent_s or not start_ok(base) or not still:
                invalid.add('RESET_GT')
        elif s.seq != prev.seq+1 or abs(s.time_s-prev.time_s-p.dt_s) > 1e-8:
            invalid.add('GT_GAP')
        if reset.acknowledged_s < s.time_s < goal_sent_s:
            fresh = True
        if s.time_s < goal_sent_s and (not still or not start_ok(base)):
            invalid.add('RESET_GT')
        if s.pose_write is True:
            failures.add('POSE_WRITE')
        elif s.pose_write is not False:
            invalid.add('POSE_WRITE_UNKNOWN')
        if not isinstance(s.hits,tuple) or any(not isinstance(x,str) or not x for x in s.hits):
            invalid.add('COLLISION_COVERAGE')
        else:
            hits = set(s.hits)
            events += len(hits-active)
            active = hits
            if hits:
                failures.add('COLLISION')
        if still and s.time_s >= goal_sent_s:
            window.append((s.time_s,center))
        else:
            window.clear()
        prev = s
    if not fresh:
        invalid.add('RESET_GT')
    if prev is None or prev.time_s < goal_sent_s:
        invalid.add('GT_MISSING')
    elif prev.time_s-goal_sent_s > p.goal_timeout_s:
        failures.add('TIMEOUT')
    if invalid or 'TIMEOUT' in failures:
        return result()
    if not window or window[-1][0]-window[0][0]+1e-10 < p.settle_s:
        failures.add('NOT_SETTLED')
        return result()
    errors = [error(c,target.center_pose) for _,c in window]
    mm, deg = errors[-1]
    # Compare against the same radian-to-degree conversion at the inclusive edge.
    if mm > 3 or deg > degrees(radians(3)):
        failures.add('PRECISION')
    drift = error(window[-1][1],window[0][1])
    return result(dict(mm=mm,deg=deg,window_s=window[-1][0]-window[0][0],
                       max_mm=max(e[0] for e in errors),max_deg=max(e[1] for e in errors),
                       drift_mm=drift[0],drift_deg=drift[1]))
