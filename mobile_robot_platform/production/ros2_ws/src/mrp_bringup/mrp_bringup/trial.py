"""Cancel old work, reset, navigate to one goal and perform exclusive fine positioning."""
import argparse
from math import hypot
import os
from pathlib import Path
import time

from action_msgs.msg import GoalStatus
from action_msgs.srv import CancelGoal
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
import rclpy
from rclpy.utilities import remove_ros_args

from mrp_bringup.bridge import Bridge, set_yaw, stamp_at
from vehicle_core.course import FINE_CAPTURE_M, SETTLED_SECONDS, TREE_NAME, digest, require, verify_run, write_json
from vehicle_core.drive import fine_command
from vehicle_core.model import STOP, Pose, Twist, raw_pose, wrap
from vehicle_core.protocol import NANO


class Trial:
    def __init__(self, bridge, evidence):
        self.bridge, self.evidence = bridge, evidence
        self.goal_handle = None

    def wait(self, predicate, timeout, failure, **tick):
        deadline = time.monotonic() + timeout
        while not predicate():
            if not rclpy.ok() or time.monotonic() >= deadline:
                raise TimeoutError(failure() if callable(failure) else failure)
            self.bridge.tick(**tick)

    def wait_fleet(self, predicate, failure):
        deadline = self.bridge.sample['stamp_ns'] + 2400 * NANO
        while not predicate():
            if not rclpy.ok() or self.bridge.sample['stamp_ns'] >= deadline:
                raise TimeoutError(failure)
            self.bridge.tick()

    def wait_motion(self, predicate, failure):
        start = self.bridge.sample['stamp_ns']
        def checked():
            require(self.bridge.sample['stamp_ns'] - start < 5*NANO, failure)
            return predicate()
        self.wait(checked, 125 if self.bridge.case.settings.get('low_rtf') else 5, failure)

    def result(self, future, timeout, failure, **tick):
        self.wait(future.done, timeout, failure, **tick)
        return future.result()

    def record(self, event):
        sample = self.bridge.sample
        mark = {'kind': event, 'seq': sample['seq'], 'stamp_ns': sample['stamp_ns']}
        self.evidence['events'].append(mark)
        return mark

    def change_phase(self, name):
        bridge = self.bridge
        bridge.send('phase', phase=name)
        self.wait(lambda: bridge.sample['phase'] == name, 2, f'Isaac did not acknowledge {name}')
        return self.record(name)

    def clear_goals(self):
        bridge = self.bridge
        response = self.result(bridge.cancel.call_async(CancelGoal.Request()), 5, 'cancel-all request timed out')
        require(response.return_code == CancelGoal.Response.ERROR_NONE or (
            response.return_code == CancelGoal.Response.ERROR_REJECTED and not response.goals_canceling
            and not bridge.active_goals), 'an earlier NavigateToPose goal could not be canceled')
        pending = {bytes(info.goal_id.uuid) for info in response.goals_canceling}
        terminal = (GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_CANCELED, GoalStatus.STATUS_ABORTED)
        self.wait(lambda: not bridge.active_goals and all(bridge.goal_status_codes.get(goal) in terminal for goal in pending),
                  8, 'old NavigateToPose goal is still active or its terminal status was not confirmed')
        bridge.nav = None
        self.evidence['cancel_all_code'] = response.return_code
        self.record('goals_cleared')

    def preflight(self):
        bridge = self.bridge
        self.wait(bridge.connect, 200, 'local Isaac socket did not become available (check isaac_result.json)')
        self.wait(lambda: bridge.sample is not None, 2, 'no vehicle feedback from Isaac')
        bridge.send('hello', case_sha256=bridge.case_hash)
        self.wait(bridge.ready_interfaces, 60, lambda: 'ROS preflight did not match: ' + str(bridge.interface_wait))
        for name, client in bridge.lifecycle.items():
            deadline = time.monotonic() + 10
            while True:
                state = self.result(client.call_async(GetState.Request()), 3, f'{name} get_state timed out')
                if state.current_state.id == State.PRIMARY_STATE_ACTIVE:
                    break
                require(time.monotonic() < deadline, f'{name} remained {state.current_state.label}')
                retry_at = time.monotonic() + 0.15
                self.wait(lambda: time.monotonic() >= retry_at, 0.5, f'{name} lifecycle check interrupted')
        self.evidence['map_data_sha256'] = bridge.map_signature()
        self.record('ros_preflight')
        self.clear_goals()
        bridge.send('reset')
        if 'shared_start' in bridge.case.settings.get('fleet', {}):
            self.wait_fleet(lambda: bridge.reset_sample is not None, 'shared start queue timeout')
        self.wait(lambda: bridge.reset_sample is not None and bridge.sample['phase'] == 'ready' and
                  bridge.stopped() and bridge.transforms_ready() and bridge.ready_interfaces(),
                  5, 'reset ground truth, TF, or reset acknowledgement absent')
        reset_raw = bridge.reset_sample
        expected = bridge.model.base(bridge.case.start)
        got = bridge.case.map_from_world.compose(raw_pose(reset_raw))
        require(tuple(reset_raw['drive_vxyw']) == STOP.vector and hypot(got.x - expected.x, got.y - expected.y) <= 0.001
                and abs(wrap(got.yaw - expected.yaw)) <= 0.001 and not any(reset_raw['steer_rad'])
                and not any(reset_raw['wheel_position_rad']), 'vehicle or wheel reset differs from registered start')
        self.evidence['reset_seq'] = reset_raw['seq']
        bridge.nav = None
        self.record('reset_confirmed')
        if 'fleet' in bridge.case.settings:
            self.wait_fleet(lambda: bridge.sample['dispatched'], 'fleet dispatch timeout')
            self.evidence['dispatch_seq'] = bridge.sample['seq']
            bridge.nav = None

    def route_wait(self, predicate, timeout):
        bridge = self.bridge
        deadline = time.monotonic()+timeout
        last = None
        while not predicate():
            require(rclpy.ok() and time.monotonic()<deadline,'pullout route transition timed out')
            bridge.tick()
            bridge.nav = None
            stamp = bridge.sample['stamp_ns']
            if stamp != last:
                bridge.send('drive',phase='nav',source_ns=stamp,twist=STOP.components())
                last = stamp

    def redirect(self, center):
        bridge = self.bridge
        self.route_wait(lambda: bridge.stopped() and not bridge.active_goals,60)
        bridge.own_goal = bridge.nav = None
        bridge.route_after = bridge.sample['stamp_ns']+1
        goal = bridge.model.base(center)
        msg = NavigateToPose.Goal()
        msg.behavior_tree = str(bridge.run_dir/TREE_NAME)
        msg.pose.header.frame_id = 'map'
        msg.pose.header.stamp = stamp_at(bridge.sample['stamp_ns'])
        msg.pose.pose.position.x, msg.pose.pose.position.y = goal.x,goal.y
        set_yaw(msg.pose.pose.orientation,goal.yaw)
        future = bridge.action.send_goal_async(msg,feedback_callback=bridge.action_feedback)
        self.route_wait(future.done,5)
        self.goal_handle = future.result()
        require(self.goal_handle.accepted,'redirected goal rejected')
        bridge.own_goal = bytes(self.goal_handle.goal_id.uuid)
        bridge.action_feedback_wall = time.monotonic()
        return self.goal_handle.get_result_async()

    def retreat(self, request, original):
        b = self.bridge
        token = request['token']
        require(request['bay'] in b.case.settings['fleet']['pullouts'][b.case.robot],
                'unreviewed retreat goal')
        log = dict(request,original_uuid=b.own_goal.hex())
        self.evidence.setdefault('retreats',[]).append(log)
        cancel = self.goal_handle.cancel_goal_async()
        self.route_wait(lambda: cancel.done() and original.done(),10)
        require(original.result().status==GoalStatus.STATUS_CANCELED,'original goal not cancelled')
        log['cancelled'] = True
        detour = self.redirect(Pose(*request['bay']))
        log['detour_uuid'] = b.own_goal.hex()
        while not detour.done():
            b.tick(drive=True)
            require(rclpy.ok() and time.monotonic()-b.action_feedback_wall<3,'pullout feedback lost')
        require(detour.result().status==GoalStatus.STATUS_SUCCEEDED and detour.result().result.error_code==0,
                'Nav2 could not reach pullout')
        self.route_wait(lambda: b.stopped() and not b.active_goals,60)
        b.send('refuge',token=token)
        self.route_wait(lambda: b.sample.get('retreat',{}).get('state')=='resume',1000)
        b.send('resumed',token=token)
        self.route_wait(lambda: not b.sample.get('retreat'),5)
        result = self.redirect(b.case.goal)
        log.update(resume_uuid=b.own_goal.hex(),resume_ns=b.sample['stamp_ns'])
        self.evidence['goal_uuid'] = b.own_goal.hex()
        return result

    def navigate(self):
        bridge = self.bridge
        goal = bridge.model.base(bridge.case.goal)
        msg = NavigateToPose.Goal()
        msg.behavior_tree = str(bridge.run_dir / TREE_NAME)
        msg.pose.header.frame_id = 'map'
        msg.pose.header.stamp = stamp_at(bridge.sample['stamp_ns'])
        msg.pose.pose.position.x, msg.pose.pose.position.y = goal.x, goal.y
        set_yaw(msg.pose.pose.orientation, goal.yaw)
        self.record('goal_sent')
        future = bridge.action.send_goal_async(msg, feedback_callback=bridge.action_feedback)
        self.goal_handle = self.result(future, 5, 'NavigateToPose goal response timed out')
        require(self.goal_handle.accepted, 'NavigateToPose goal was rejected')
        bridge.own_goal = bytes(self.goal_handle.goal_id.uuid)
        self.evidence['goal_uuid'] = bridge.own_goal.hex()
        bridge.action_feedback_wall = time.monotonic()
        result_future = self.goal_handle.get_result_async()
        self.change_phase('nav')
        deadline = bridge.sample['stamp_ns'] + 150 * NANO
        while not result_future.done():
            bridge.tick(drive=True)
            request = bridge.sample.get('retreat')
            if request and request['state']=='retreat' and not result_future.done():
                result_future = self.retreat(request,result_future)
            now = time.monotonic()
            require(rclpy.ok() and bridge.sample['stamp_ns'] < deadline, 'NavigateToPose timed out')
            require(now - bridge.action_feedback_wall < 3, 'NavigateToPose feedback lost')
        result = result_future.result()
        self.evidence['nav_status'] = result.status
        self.evidence['nav_error_code'] = result.result.error_code
        self.change_phase('nav_stop')
        require(result.status == GoalStatus.STATUS_SUCCEEDED and result.result.error_code == 0,
                f'NavigateToPose failed (status {result.status}, error {result.result.error_code})')
        self.wait_motion(bridge.stopped, 'vehicle did not stop after NavigateToPose')
        got = bridge.case.map_from_world.compose(raw_pose(bridge.sample))
        require(hypot(got.x - goal.x, got.y - goal.y) <= FINE_CAPTURE_M,
                'post-navigation raw GT is outside the precision controller capture distance')
        self.record('nav_stopped')

    def precise_stop(self):
        bridge = self.bridge
        goal = bridge.model.base(bridge.case.goal)
        self.change_phase('fine')
        deadline = bridge.sample['stamp_ns'] + 40 * NANO
        last_seq = 0
        while True:
            bridge.tick()
            require(rclpy.ok() and bridge.sample['stamp_ns'] < deadline, 'precision approach did not converge')
            sample = bridge.sample
            if sample['seq'] == last_seq:
                continue
            last_seq = sample['seq']
            base = bridge.case.map_from_world.compose(raw_pose(sample))
            finishing = deadline - sample['stamp_ns'] <= NANO
            command, complete = fine_command(bridge.model, base, goal, Twist.from_vector(sample['drive_vxyw']),
                                             finishing=finishing)
            if complete and bridge.stopped():
                self.evidence['fine_exit'] = 'final_second_within_tolerance' if finishing else 'converged'
                break
            bridge.send('drive', phase='fine', source_ns=sample['stamp_ns'], twist=command.components())
        self.change_phase('settle')
        settle_ns = bridge.sample['phase_stamp_ns']
        self.wait_motion(lambda: bridge.sample['stamp_ns'] - settle_ns >= SETTLED_SECONDS * NANO and bridge.stopped(),
                         'vehicle did not provide a stopped window')
        self.evidence['settle_phase_ns'] = settle_ns
        self.evidence['settled_seq'] = bridge.sample['seq']
        self.change_phase('done')
        if 'fleet' in bridge.case.settings:
            self.wait_fleet(lambda: bridge.sample['fleet_done'], 'fleet finish timeout')

    def stop_and_cancel(self, reason):
        bridge = self.bridge
        if bridge.sample and bridge.wire and not bridge.wire.closed:
            try:
                bridge.send('abort', reason=reason)
            except OSError:
                pass  # A disconnected link independently latches stop in Isaac.
        if not rclpy.ok() or not bridge.cancel.service_is_ready():
            return False
        future = bridge.cancel.call_async(CancelGoal.Request())
        deadline = time.monotonic() + 2
        while rclpy.ok() and not future.done() and time.monotonic() < deadline:
            rclpy.spin_once(bridge, timeout_sec=0.02)
        return (future.done() and future.result() is not None and
                future.result().return_code == CancelGoal.Response.ERROR_NONE)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run', type=Path, required=True)
    args = parser.parse_args(remove_ros_args()[1:])
    run_dir = args.run.resolve()
    case_hash = digest(run_dir / 'case.json')
    if os.environ.get('ROS_DISTRO') != 'jazzy':
        parser.exit(2, 'ROS_DISTRO must be jazzy\n')
    with (run_dir / 'ros_trial.started').open('x', encoding='utf-8') as lock:
        lock.write(case_hash + '\n')
    evidence = {'status': 'failed', 'case_sha256': case_hash, 'events': []}
    bridge = trial = None
    try:
        case = verify_run(run_dir)
        rclpy.init()
        bridge = Bridge(case, run_dir, case_hash)
        trial = Trial(bridge, evidence)
        trial.preflight()
        trial.navigate()
        trial.precise_stop()
        evidence['status'] = 'finished'
    except (Exception, KeyboardInterrupt) as exc:
        evidence['fault'] = f'{type(exc).__name__}: {exc}'
        if trial:
            try:
                evidence['cancel_confirmed'] = trial.stop_and_cancel(evidence['fault'])
            except Exception as cancel_error:
                evidence['cancel_failure'] = str(cancel_error)
        if bridge:
            bridge.get_logger().error(evidence['fault'])
        else:
            raise
    finally:
        if bridge:
            evidence['plan_observations'] = bridge.plan_observations
            evidence['timing'] = bridge.timing
        write_json(run_dir / 'ros_trial.json', evidence)
        if bridge:
            bridge.close()
        if rclpy.ok():
            rclpy.shutdown()
    return 0 if evidence['status'] == 'finished' else 1
