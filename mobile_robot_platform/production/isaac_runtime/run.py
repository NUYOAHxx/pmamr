"""Run one formal course with the Isaac Sim 5.1.0 bundled Python."""
import argparse
import json
from pathlib import Path
import re
import socket
import sys
import time

from vehicle_core.course import DT, digest, require, verify_run, write_json
from vehicle_core.drive import Actuation, checked_step, measured_twist
from vehicle_core.model import raw_pose
from vehicle_core.protocol import NANO, Ownership, Wire


def serve(app, scene, run_dir, raw_stream, case_hash, render):
    from isaac_runtime.scene import SCAN_PERIOD_STEPS

    model = scene.model
    control = Ownership(case_hash, model)
    socket_path = run_dir / 'io.sock'
    wire = None
    actual = Actuation.stopped(model)
    spins = [0.0] * len(model.wheels)
    previous_steers = list(actual.steers)
    sequence = collision_count = 0
    next_tick = time.monotonic()
    connection_deadline = next_tick + 180
    first_done = None
    last_scan_seq = None
    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as server:
        server.bind(str(socket_path))
        server.listen(1)
        server.setblocking(False)
        try:
            while app.is_running():
                scene.simulation.step(render=render)
                wall = time.monotonic()
                stamp = round(scene.simulation.current_time * NANO)
                dt = control.check_clock(stamp, wall)
                if scene.changed_environment:
                    control.stop(f'static USD changed after coverage preflight: {scene.changed_environment}')
                reset = False
                if wire is None:
                    try:
                        client, _ = server.accept()
                        wire = Wire(client)
                        connection_deadline = wall + 5
                    except BlockingIOError:
                        pass
                if wire and not wire.closed and dt:
                    try:
                        for msg in wire.poll():
                            if control.receive(msg, wall, actual.twist):
                                require(not scene.chassis_hits(scene.start), 'reset pose became obstructed')
                                scene.set_pose(scene.start)
                                actual = Actuation.stopped(model)
                                spins = [0.0] * len(model.wheels)
                                reset = True
                    except (ConnectionError, OSError, ValueError) as exc:
                        control.stop(f'vehicle link failed: {exc}')
                if wire and wire.closed:
                    if control.phase == 'done':
                        break
                    control.stop('ROS vehicle feedback channel disconnected')
                if not control.connected and wall > connection_deadline:
                    control.stop('ROS did not complete the vehicle handshake')
                if control.phase == 'done':
                    first_done = wall if first_done is None else first_done
                    if wall - first_done > 2:
                        break

                previous = candidate = scene.pose()
                previous_rates = actual.rates
                demand = control.target(wall)
                occupants = scene.chassis_hits(previous)
                swept = []
                if occupants:
                    collision_count += 1
                    control.stop(f'occupied vehicle chassis: {occupants}')
                if not control.fault and dt and control.phase in ('nav', 'nav_stop', 'fine', 'settle'):
                    candidate, actual, swept = checked_step(model, previous, actual, demand, dt, scene.chassis_hits)
                    if swept:
                        collision_count += 1
                        control.stop(f'blocked swept vehicle movement: {swept}')
                if control.fault:
                    actual = actual.lock()
                if dt or control.fault:
                    rates = actual.rates if model.steering or control.fault else tuple(
                        (old + new) / 2 for old, new in zip(previous_rates, actual.rates))
                    spins = [pos + dt * rate for pos, rate in zip(spins, rates)]
                    # Commit translation only after the current joint positions read back correctly.
                    steers, spins = scene.set_wheels(actual, spins)
                    if not control.fault and candidate != previous:
                        scene.set_pose(candidate)
                    raw = scene.raw()
                    measured = measured_twist(previous, raw_pose(raw), dt)
                    if abs(raw['xyz'][2] - scene.floor_z) > 1e-6 or max(abs(q) for q in raw['xyzw'][:2]) > 1e-6:
                        control.stop('vehicle USD world pose left the planar model')
                    if not model.holonomic and abs(measured.vy) > 1e-6:
                        control.stop('differential USD ground truth shows lateral motion')
                    if control.fault:
                        actual = actual.lock()
                    steer_rates = [(angle - old) / dt if dt and not reset else 0.0
                                   for angle, old in zip(steers, previous_steers)]
                    previous_steers = steers
                    sequence += 1
                    sample = dict(raw, kind='sample', seq=sequence, stamp_ns=stamp, phase=control.phase,
                                  phase_stamp_ns=control.phase_stamp, reset=reset, coverage_ok=True,
                                  collision_count=collision_count, current_hits=occupants, sweep_hits=swept,
                                  fault=control.fault, source_ns=control.command_stamp, model=model.name,
                                  actuation=actual.mode, demand_vxyw=list(demand.vector), drive_vxyw=list(actual.twist.vector),
                                  wheel_rad_s=list(actual.rates), wheel_position_rad=spins,
                                  steer_rad=steers, steer_rad_s=steer_rates, measured_vxyw=list(measured.vector))
                    raw_stream.write(json.dumps(sample, allow_nan=False) + '\n')
                    raw_stream.flush()
                    if wire and not wire.closed:
                        if last_scan_seq is None or sequence - last_scan_seq >= SCAN_PERIOD_STEPS:
                            sample['scan'] = scene.scan(raw_pose(raw))
                            last_scan_seq = sequence
                        try:
                            wire.send(sample)
                        except (ConnectionError, OSError) as exc:
                            control.stop(f'cannot publish vehicle feedback: {exc}')
                if control.fault:
                    break
                next_tick += DT
                if next_tick < wall - DT:
                    next_tick = wall
                delay = next_tick - time.monotonic()
                if delay > 0:
                    time.sleep(delay)
        finally:
            if wire:
                wire.close()
            socket_path.unlink()
    return {'status': 'done' if control.phase == 'done' else 'failed', 'fault': control.fault,
            'last_seq': sequence, 'collision_count': collision_count}


def verify_install(root):
    version = (root / 'VERSION').read_text(encoding='utf-8').strip()
    require(re.match(r'^5\.1\.0(?:$|[+\-\s])', version), f'expected Isaac Sim 5.1.0, found {version}')
    require(Path(sys.executable).resolve().is_relative_to(root), 'use this installation’s python.sh')
    return version


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run', type=Path, required=True)
    parser.add_argument('--isaac-root', type=Path, required=True)
    parser.add_argument('--gui', action='store_true')
    args = parser.parse_args()
    run_dir = args.run.resolve()
    case = verify_run(run_dir)
    case_hash = digest(run_dir / 'case.json')
    app = None
    summary = {'status': 'failed', 'fault': 'runtime exited before completing the trial'}
    # Exclusive creation prevents reusing prior evidence for another trial.
    with (run_dir / 'raw_gt.jsonl').open('x', encoding='utf-8') as raw:
        try:
            version = verify_install(args.isaac_root.resolve())
            from isaacsim import SimulationApp
            app = SimulationApp({'headless': not args.gui})
            from isaac_runtime.scene import Scene
            scene = Scene(app, case)
            write_json(run_dir / 'isaac_preflight.json', dict(scene.preflight, version=version, case_sha256=case_hash))
            summary = serve(app, scene, run_dir, raw, case_hash, args.gui)
        except KeyboardInterrupt:
            summary['fault'] = 'Isaac interrupted'
        except Exception as exc:
            summary['fault'] = f'{type(exc).__name__}: {exc}'
            raise
        finally:
            write_json(run_dir / 'isaac_result.json', dict(summary, case_sha256=case_hash))
            if app:
                app.close()
    return 0 if summary['status'] == 'done' else 1


if __name__ == '__main__':
    raise SystemExit(main())
