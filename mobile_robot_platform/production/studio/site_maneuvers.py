"""Single-process, offline gate-to-stop-to-exit trials for the site_stations CSV.

Run with python -B -m studio.site_maneuvers site_stations.csv maneuvers.csv.
Every row is independent. No route, Nav2 handoff, or next-leg plan is simulated.
"""
import argparse
import base64
from copy import copy
import csv
import json
from math import degrees, hypot, radians
from pathlib import Path
import sys
from unittest.mock import patch
import zlib

from tools.planar_field import PROJECT_HOLD_S, departure_trial, precision_trial
from tools.planar_guard import corner_radius, swept_free
from tools.planar_project import ProjectField
from vehicle_core import drive
from vehicle_core.course import DT, SITE, load_grid, map_assets, read_json, require
from vehicle_core.mechanics import selection
from vehicle_core.model import Pose, STOP, load_model, wrap
from vehicle_core.nav_config import arrival_limits, within_target
from vehicle_core.slot import departure, entry


# Body-centre frame, millimetres and degrees. Yaw alone never translates the centre.
OFFSETS = dict(nominal=(0, 0, 0), forward=(10, 0, 0), backward=(-10, 0, 0),
               left=(0, 10, 0), right=(0, -10, 0), yaw_plus=(0, 0, 2), yaw_minus=(0, 0, -2))


def _site():
    settings = read_json(SITE)
    assets = map_assets(settings, SITE.parent)
    grid = load_grid(assets['map_yaml'], assets.get('map_image') or assets['map_pgm'])
    require(not settings.get('parked'), 'expected single-vehicle site without parked obstacles')
    return dict(width=grid.width, height=grid.height, origin=grid.origin, resolution=grid.resolution,
                cells=base64.b64encode(zlib.compress(grid.data)), station=False, settings=settings)


def _xyz(pose):
    return [pose.x, pose.y, pose.yaw]


def _field(site, row):
    """Reconstruct the frozen straight stroke, never search or adjust the target."""
    require(row['status'] == 'ok', 'expected a usable site candidate')
    size = float(row['body_length_mm']), float(row['body_width_mm']), 612
    model = load_model(selection(row['model'], size, 1.2))
    x0, y0, x1, y1 = model.envelope
    require(abs((x1-x0)*1000-float(row['envelope_length_mm'])) <= .001 and
            abs((y1-y0)*1000-float(row['envelope_width_mm'])) <= .001, 'vehicle envelope changed')
    require(float(row['clearance_mm']) == site['settings']['clearance_m']['static']*1000 >= 100,
            'unexpected site clearance')
    target = Pose(float(row['center_x_m']), float(row['center_y_m']), float(row['yaw_rad']))
    back, out = float(row['entry_mm'])/1000, float(row['exit_mm'])/1000
    turn = radians(float(row['turn_deg']))
    require(out >= back > 0 and turn != 0, 'missing insertion or departure')
    gate = _xyz(entry(target, back))
    plan = dict(strategy='normal', automatic=model.holonomic, gate=gate, back_m=back, lateral_m=0.,
                exit_gate=_xyz(entry(target, out)), turn_rad=turn)
    return ProjectField(dict(site, start=gate, target=_xyz(target), entry=plan), model)


class _Audit:
    """Observe the real actuator state, omitted from the trials' on_step callback."""

    def __init__(self, field, start, steers):
        self.field, self.pose, self.steers = field, start, tuple(steers)
        self.radius = corner_radius(field)
        self.frames = 0
        self.quiet = {}
        self.phase = ''
        self.peak_angle = self.peak_rate = self.peak_wheel = 0.
        self.joints_ok = self.sweep_ok = True
        self.violation = ''
        self.motion_step = drive.motion_step

    def observe(self, model, pose, state, demand, dt):
        # Only installed inside this one CLI trial. Return the original result unchanged.
        result = self.motion_step(model, pose, state, demand, dt)
        self.frame = pose, state, demand, dt, result
        return result

    def tick(self, stage, phase, pose, twist, target):
        before, old, cmd, dt, (after, new, _) = self.frame
        require(before == self.pose and after == pose and new.twist == twist and dt == DT
                and old.steers == self.steers, 'discontinuous frame or steering handoff')
        self.frames += 1
        self.phase = phase
        for wheel, prev, angle, speed in zip(self.field.model.wheels, old.steers, new.steers,
                                             new.rates, strict=True):
            rate = abs(angle-prev)/dt
            self.peak_angle = max(self.peak_angle, abs(angle))
            self.peak_rate = max(self.peak_rate, rate)
            self.peak_wheel = max(self.peak_wheel, abs(speed))
            if not (wheel.steer_min-1e-10 <= angle <= wheel.steer_max+1e-10 and
                    rate <= wheel.steer_rate+1e-10 and abs(speed) <= wheel.max_rad_s+1e-10):
                self.joints_ok = False
                self.violation = self.violation or f'{phase} frame {self.frames}: {wheel.name} joint limit'
        # Both trials already check the padded full envelope at every endpoint.
        # Independently cover the continuous motion between consecutive poses.
        if pose != before and not swept_free(self.field, before, drive.measured_twist(before, pose, dt),
                                             dt, self.radius):
            self.sweep_ok = False
            self.violation = self.violation or f'{phase} frame {self.frames}: swept clearance'
        stopped = (old.twist == cmd == twist == STOP and pose == before and not any(new.rates)
                   and old.steers == new.steers)
        self.quiet[phase] = self.quiet.get(phase, 0)+1 if stopped else 0
        self.pose, self.steers = pose, new.steers

    def report(self, stage, result, target):
        require(self.frames == round(result['elapsed_s']/DT) and _xyz(self.pose) == result['final_base']
                and list(self.steers) == result['final_steers'], 'incomplete controller trace')
        center = self.field.model.center(self.pose)
        distance = hypot(center.x-target.x, center.y-target.y)
        yaw = wrap(center.yaw-target.yaw)
        phases = (self.phase,) if stage == 'precision' else ('exit', 'turn', 'depart')
        hold = min(self.quiet.get(p, 0) for p in phases)*DT
        failure = result['failure'] or self.violation
        if not failure and hold < PROJECT_HOLD_S:
            failure = 'missing stationary hold'
        if not failure and stage == 'precision' and not within_target(distance, yaw):
            failure = 'outside original target band'
        info = dict(status='failed' if failure else 'passed', failure=failure, frames=self.frames,
                    last_phase=self.phase, elapsed_s=round(result['elapsed_s'], 6),
                    hold_s=round(hold, 6), reverse_mm=result['reverse_m']*1000,
                    center_x_m=center.x, center_y_m=center.y, yaw_rad=center.yaw,
                    error_mm=distance*1000, error_deg=degrees(yaw),
                    sweep_ok=self.sweep_ok, joints_ok=self.joints_ok, violation=self.violation,
                    peak_steer_deg=degrees(self.peak_angle), peak_steer_deg_s=degrees(self.peak_rate),
                    peak_wheel_rad_s=self.peak_wheel, final_steers_rad=json.dumps(self.steers))
        return {f'{stage}_{key}': value for key, value in info.items()}


def trial(template, name):
    field = copy(template)
    model = field.model
    gate = Pose(*field.entry['gate'])
    dx, dy, angle = OFFSETS[name]
    center = gate if name == 'nominal' else gate.compose(Pose(dx/1000, dy/1000, radians(angle)))
    field.start = model.base(center)
    initial = drive.Actuation.stopped(model)
    margin = field.map.available_margin(center, model, 2.)
    row = dict(perturbation=name, dx_mm=dx, dy_mm=dy, dyaw_deg=angle,
               gate_x_m=gate.x, gate_y_m=gate.y, start_x_m=center.x, start_y_m=center.y,
               start_yaw_rad=center.yaw, start_margin_mm=None if margin is None else margin*1000,
               start_ok=field.pose_free(field.start), precision_status='not_run',
               departure_status='not_run', passed=False)
    if not row['start_ok']:
        row['failure'] = 'start static clearance' if margin is not None else 'start footprint contact'
        return row
    audit = _Audit(field, field.start, initial.steers)
    with patch.object(drive, 'motion_step', audit.observe):
        fine = precision_trial(field, model, field.start, initial=initial, hold=PROJECT_HOLD_S,
                               tolerance=arrival_limits(), on_step=audit.tick)
    row.update(audit.report('precision', fine, field.destination), joined_insertion=fine['joined_insertion'])
    if row['precision_status'] != 'passed':
        row['failure'] = row['precision_failure']
        return row
    # Transfer the actual base and all joint angles, never snap to the station.
    audit = _Audit(field, Pose(*fine['final_base']), fine['final_steers'])
    with patch.object(drive, 'motion_step', audit.observe):
        out = departure_trial(field, model, fine, PROJECT_HOLD_S, on_step=audit.tick)
    _, end = departure(model, Pose(*field.entry['exit_gate']), field.entry['turn_rad'])
    row.update(audit.report('departure', out, end))
    row.update(passed=row['departure_status'] == 'passed', failure=row['departure_failure'])
    return row


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('candidates', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    require(not args.output.exists(), 'use a new output path')
    site = _site()
    with args.candidates.open(encoding='utf-8-sig', newline='') as source:
        candidates = list(csv.DictReader(source))
    keys = ('model', 'body_length_mm', 'body_width_mm', 'envelope_length_mm', 'envelope_width_mm',
            'mode', 'id', 'center_x_m', 'center_y_m', 'yaw_rad', 'entry_mm', 'exit_mm', 'turn_deg',
            'clearance_mm')
    results = []
    for index, candidate in enumerate(candidates, 1):
        field = _field(site, candidate)
        frozen = {k: candidate[k] for k in keys}
        results.extend(frozen | trial(field, name) for name in OFFSETS)
        if index % 8 == 0:
            batch = results[-8*len(OFFSETS):]
            print(index, '/', len(candidates), frozen['model'], frozen['body_length_mm'], frozen['mode'],
                  'passed', sum(r['passed'] for r in batch), '/', len(batch),
                  'failures', [(r['id'], r['perturbation'], r['failure']) for r in batch if not r['passed']],
                  file=sys.stderr, flush=True)
    require(results, 'empty site table')
    with args.output.open('x', encoding='utf-8', newline='') as dest:
        writer = csv.DictWriter(dest, fieldnames=list(dict.fromkeys(k for r in results for k in r)))
        writer.writeheader()
        writer.writerows(results)
    print(f"{sum(r['passed'] for r in results)}/{len(results)} local trials passed", file=sys.stderr)


if __name__ == '__main__':
    main()
