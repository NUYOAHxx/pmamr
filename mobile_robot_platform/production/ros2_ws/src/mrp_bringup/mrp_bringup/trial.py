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
from nav2_msgs.srv import ClearEntireCostmap
import rclpy
from rclpy.utilities import remove_ros_args

from mrp_bringup.bridge import Bridge, set_yaw, stamp_at
from vehicle_core.course import FINE_CAPTURE_M, SETTLED_SECONDS, TREE_NAME, digest, require, verify_run, write_json
from vehicle_core.drive import PrecisionApproach
from vehicle_core.model import STOP, Pose, Twist, raw_pose, wrap
from vehicle_core.protocol import NANO


class TargetFailure(Exception):
    def __init__(self,code,message):
        super().__init__(message)
        self.code = code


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
        pending.update(bridge.pending_cancel)
        terminal = (GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_CANCELED, GoalStatus.STATUS_ABORTED)
        self.wait(lambda: not bridge.active_goals and all(bridge.goal_status_codes.get(goal) in terminal for goal in pending),
                  8, 'old NavigateToPose goal is still active or its terminal status was not confirmed')
        bridge.nav = None
        bridge.pending_cancel.clear()
        self.evidence['cancel_all_code'] = response.return_code
        self.record('goals_cleared')

    def clear_costmaps(self):
        bridge = self.bridge
        for scope in ('global','local'):
            service = f'{scope}_costmap/clear_entirely_{scope}_costmap'
            client = bridge.create_client(ClearEntireCostmap,service)
            try:
                self.wait(client.service_is_ready,10,service+' unavailable')
                response = self.result(client.call_async(ClearEntireCostmap.Request()),10,service+' timed out')
                require(response is not None,service+' failed')
            finally:
                bridge.destroy_client(client)
        barrier = bridge.sample['stamp_ns']
        self.wait(lambda: bridge.scan_stamp is not None and bridge.scan_stamp>barrier
                  and bridge.transforms_ready() and bridge.stopped() and not bridge.active_goals,
                  15,'missing fresh scan/TF after costmap reset')
        bridge.nav = None
        self.evidence['costmaps_cleared_ns'] = barrier
        self.evidence['post_clear_scan_ns'] = bridge.scan_stamp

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
                self.wait(lambda retry_at=retry_at: time.monotonic() >= retry_at, 0.5, f'{name} lifecycle check interrupted')
        from mrp_bringup.nav_audit import readback
        audit = self.evidence['navigation_readback'] = readback(bridge)
        if audit['status'] == 'mismatch':
            raise ValueError('Nav2 parameters differ from frozen settings: ' + ', '.join(audit['differences']))
        if audit['status'] != 'matched':
            raise ValueError('Nav2 parameter readback incomplete; see ros_trial.json')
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
                and abs(wrap(got.yaw - expected.yaw)) <= 0.001 and max(map(abs,reset_raw['steer_rad'])) <= (.005 if 'physical' in reset_raw else 0)
                and not any(reset_raw['wheel_position_rad']), 'vehicle or wheel reset differs from registered start')
        self.evidence['reset_seq'] = reset_raw['seq']
        bridge.nav = None
        self.record('reset_confirmed')
        if self.evidence.get('series'):
            self.clear_costmaps()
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
        bridge.begin_route()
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
        result = self.redirect(b.case.nav_goal)
        log.update(resume_uuid=b.own_goal.hex(),resume_ns=b.sample['stamp_ns'])
        self.evidence['goal_uuid'] = b.own_goal.hex()
        return result

    def change_gate(self, original, deadline):
        bridge = self.bridge
        old = bridge.own_goal.hex()
        cancel = self.goal_handle.cancel_goal_async()
        self.route_wait(lambda: cancel.done() and original.done(),10)
        require(original.result().status==GoalStatus.STATUS_CANCELED,'unconfirmed gate cancellation')
        self.route_wait(lambda: bridge.stopped() and not bridge.active_goals,60)
        barrier = bridge.sample['stamp_ns']
        self.route_wait(lambda: bridge.scan_stamp and bridge.scan_stamp>barrier
                        and bridge.sample['stamp_ns']>bridge.scan_stamp,10)
        request = bridge.sample.get('gate_request')
        if not request:
            self.evidence.setdefault('gate_retries',[]).append(old)
            if len(self.evidence['gate_retries'])>2:
                raise TargetFailure('gate_blocked','unstable gate visibility')
        else:
            index = request['index']
            if index is None or bridge.sample['stamp_ns']>=deadline:
                raise TargetFailure('gate_blocked','no unblocked alternate approach')
            bridge.send('gate',index=index)
            self.route_wait(lambda: bridge.sample.get('gate_index')==index,5)
            from vehicle_core.live_bay import apply
            apply(bridge.case,index)
        future = self.redirect(bridge.case.nav_goal)
        self.evidence['goal_uuid'] = bridge.own_goal.hex()
        if request:
            self.evidence.setdefault('gate_changes',[]).append(dict(request,seq=bridge.gate_seq,
                cancelled=True,old_uuid=old,new_uuid=bridge.own_goal.hex()))
        return future

    def navigate(self):
        bridge = self.bridge
        goal = bridge.model.base(bridge.case.nav_goal)
        bridge.begin_route()
        msg = NavigateToPose.Goal()
        msg.behavior_tree = str(bridge.run_dir / TREE_NAME)
        msg.pose.header.frame_id = 'map'
        msg.pose.header.stamp = stamp_at(bridge.sample['stamp_ns'])
        msg.pose.pose.position.x, msg.pose.pose.position.y = goal.x, goal.y
        set_yaw(msg.pose.pose.orientation, goal.yaw)
        self.record('goal_sent')
        future = bridge.action.send_goal_async(msg, feedback_callback=bridge.action_feedback)
        self.goal_handle = self.result(future, 5, 'NavigateToPose goal response timed out')
        if not self.goal_handle.accepted:
            raise TargetFailure('goal_rejected','NavigateToPose goal was rejected')
        bridge.own_goal = bytes(self.goal_handle.goal_id.uuid)
        self.evidence['goal_uuid'] = bridge.own_goal.hex()
        bridge.action_feedback_wall = time.monotonic()
        result_future = self.goal_handle.get_result_async()
        self.change_phase('nav')
        deadline = bridge.sample['stamp_ns'] + 150 * NANO
        while not result_future.done():
            bridge.tick(drive=True)
            if bridge.sample.get('gate_request') and not result_future.done():
                result_future = self.change_gate(result_future,deadline)
                goal = bridge.model.base(bridge.case.nav_goal)
            request = bridge.sample.get('retreat')
            if request and request['state']=='retreat' and not result_future.done():
                result_future = self.retreat(request,result_future)
            now = time.monotonic()
            require(rclpy.ok() and now - bridge.action_feedback_wall < 3, 'NavigateToPose feedback lost')
            if bridge.sample['stamp_ns'] >= deadline:
                raise TargetFailure('navigation_timeout','NavigateToPose timed out')
        result = result_future.result()
        self.evidence['nav_status'] = result.status
        self.evidence['nav_error_code'] = result.result.error_code
        if bridge.sample.get('gate_request'):
            raise TargetFailure('gate_blocked','approach obstructed at handoff')
        self.change_phase('nav_stop')
        if result.status == GoalStatus.STATUS_ABORTED:
            raise TargetFailure('nav_aborted',f'NavigateToPose aborted: {result.result.error_code}')
        require(result.status == GoalStatus.STATUS_SUCCEEDED and result.result.error_code == 0,
                f'NavigateToPose failed (status {result.status}, error {result.result.error_code})')
        self.wait_motion(bridge.stopped, 'vehicle did not stop after NavigateToPose')
        got = bridge.case.map_from_world.compose(raw_pose(bridge.sample))
        options = bridge.case.settings.get('nav_tuning', {})
        from vehicle_core.course import direct_arrival
        from vehicle_core.nav_config import ARRIVAL, NATIVE_TARGET, native_arrival, is_official_controller
        center, target = bridge.model.center(got), bridge.case.nav_goal
        xy = hypot(center.x-target.x, center.y-target.y)
        yaw = wrap(center.yaw-target.yaw)
        audit = self.evidence.get('navigation_readback', {})
        plugin = audit.get('observed', {}).get('controller_server.FollowPath.plugin')
        self.evidence['controller_plugin'] = plugin
        nmpc = plugin == 'mrp_terminal::NmpcController'
        tracking = (bridge.terminal_tracking or {}) if nmpc or options.get('terminal_range_m') else {}
        outcome = self.evidence['navigation_outcome'] = dict(tracking, center_error_m=xy,
            yaw_error_rad=yaw, terminal_active=bool(tracking.get('samples')))
        # Measure before fine motion. A gate is not the requested final station pose.
        direct = direct_arrival(bridge.case.settings, bridge.case.entry_distance)
        observed = audit.get('observed', {})
        axis_critic = any(name.startswith('MrpAxis') for name in observed.get('controller_server.FollowPath.critics', []))
        limited = getattr(getattr(bridge, 'preview', None), 'limited_commands', 0)
        self.evidence.update(speed_limited_commands=limited, axis_critic=axis_critic)
        matched = (audit.get('status') == 'matched' and not axis_critic and not limited and is_official_controller(plugin)
                   and not observed.get('planner_server.GridBased.plugin', '').startswith('mrp_terminal::'))
        self.evidence['native_target_passed'] = native_arrival(outcome, matched and direct, options)
        if nmpc:
            self.evidence['steering_modes'] = list(bridge.steering_modes)
        if nmpc and (not tracking.get('samples') or not any(
                row['mode'] in ('nmpc', 'fine') for row in bridge.steering_modes)):
            raise TargetFailure('capture_missed', '缺少 NMPC 跟踪证据')
        xy_limit, yaw_limit = (options.get(k, ARRIVAL[k][2]) for k in ('goal_xy_m', 'goal_yaw_rad'))
        if direct:
            xy_limit = min(xy_limit, NATIVE_TARGET['goal_xy_m'])
            yaw_limit = min(yaw_limit, NATIVE_TARGET['goal_yaw_rad'])
        if direct or nmpc or xy_limit <= NATIVE_TARGET['goal_xy_m']:
            if not (0 <= xy <= xy_limit and abs(yaw) <= yaw_limit):
                raise TargetFailure('capture_missed', '导航停稳后车身中心或航向未达到设定精度，不能用精停补救')
        if options.get('terminal_range_m'):
            if not tracking.get('samples'):
                raise TargetFailure('capture_missed', '缺少 Nav2 末段跟踪证据')
            if (xy > options.get('goal_xy_m', ARRIVAL['goal_xy_m'][2])
                    or abs(yaw) > options.get('goal_yaw_rad', ARRIVAL['goal_yaw_rad'][2])
                    or max(tracking['overshoot_m'], tracking['reverse_m']) > 1e-9):
                raise TargetFailure('capture_missed', '前向末段未直接收敛，不能用精停覆盖导航失败')
        if hypot(got.x-goal.x,got.y-goal.y)>FINE_CAPTURE_M:
            raise TargetFailure('capture_missed','post-navigation raw GT outside capture distance')
        self.record('nav_stopped')

    def traverse(self, phase, target):
        from vehicle_core.slot import straight, rotate
        bridge = self.bridge
        self.change_phase(phase)
        case, model = bridge.case, bridge.model
        distance = hypot(case.entry_distance, case.entry_lateral)
        slope = case.entry_slope
        if phase == 'depart':
            distance, slope = model.envelope[2]-model.envelope[0], 0.
        limit = distance / min(model.fine_speed,model.reverse,model.lateral if slope else model.forward) + 15
        if phase == 'turn':
            limit = abs(case.turn)/min(.3,model.yaw_rate) + 15
        deadline = bridge.sample['stamp_ns'] + limit*NANO
        last = None
        while True:
            bridge.tick()
            require(rclpy.ok(),'ROS unavailable')
            sample = bridge.sample
            if sample['stamp_ns'] >= deadline:
                raise TargetFailure(phase+'_timeout','straight travel timeout')
            if last == sample['seq']:
                continue
            last = sample['seq']
            center = bridge.model.center(bridge.case.map_from_world.compose(raw_pose(sample)))
            try:
                if phase == 'turn':
                    command = rotate(model,model.base(center),model.base(target),case.turn)
                else:
                    command = straight(model,center,target,phase,slope)
            except ValueError as exc:
                raise TargetFailure(phase+'_deviation',str(exc)) from exc
            if command==STOP and bridge.stopped():
                return
            bridge.send('drive',phase=phase,source_ns=sample['stamp_ns'],twist=command.components())

    def precise_stop(self):
        bridge = self.bridge
        goal = bridge.model.base(bridge.case.nav_goal)
        target = bridge.case.settings.get('comparison', {}).get('target', {})
        approach = PrecisionApproach(bridge.model, goal, gate=bool(bridge.case.entry_distance),
                                     station='station_map' in target,
                                     allow_side=bridge.case.settings.get('travel_policy') != 'no_strafe')
        from vehicle_core.course import direct_arrival
        direct = direct_arrival(bridge.case.settings, bridge.case.entry_distance)
        self.change_phase('fine')
        deadline = bridge.sample['stamp_ns'] + 40 * NANO
        last_seq = 0
        while True:
            bridge.tick()
            require(rclpy.ok(),'ROS unavailable')
            if bridge.sample['stamp_ns'] >= deadline:
                from vehicle_core.visual import goal_errors
                last = bridge.sample
                base = bridge.case.map_from_world.compose(raw_pose(last))
                mm, deg = goal_errors(bridge.model, base, bridge.case.nav_goal)
                raise TargetFailure('precision_timeout',
                                    f'精停 40 秒未收敛，位置误差 {mm:.2f} mm，航向误差 {deg:.3f}°，'
                                    f'动作 {last["actuation"]}，阶段 {approach.leg}')
            sample = bridge.sample
            if sample['seq'] == last_seq:
                continue
            last_seq = sample['seq']
            base = bridge.case.map_from_world.compose(raw_pose(sample))
            finishing = not bridge.case.entry_distance and deadline - sample['stamp_ns'] <= NANO
            current = Twist.from_vector(sample['drive_vxyw'])
            if 'physical' in sample:
                current = STOP if bridge.stopped() else Twist.from_vector(sample['measured_vxyw'])
            # Preserve the evidence phase order. Never correct a point goal after Nav2.
            if direct:
                require(bridge.stopped(), 'vehicle moved after direct navigation')
                self.evidence['fine_exit'] = 'hold_only'
                break
            command, complete = approach.command(base, current, finishing=finishing)
            if complete and bridge.stopped():
                self.evidence['fine_exit'] = 'converged'
                break
            bridge.send('drive', phase='fine', source_ns=sample['stamp_ns'], twist=command.components())
        if bridge.case.entry_distance:
            self.traverse('insert',bridge.case.goal)
        self.change_phase('settle')
        settle_ns = bridge.sample['phase_stamp_ns']
        self.wait_motion(lambda: bridge.sample['stamp_ns'] - settle_ns >= SETTLED_SECONDS * NANO and bridge.stopped(),
                         'vehicle did not provide a stopped window')
        request = bridge.sample.get('gate_request')
        if request:
            index = request['index']
            if index is None:
                raise TargetFailure('exit_blocked','no safe exit turn at current gate')
            bridge.send('gate',index=index)
            self.wait_motion(lambda:bridge.sample.get('gate_index')==index,'exit handoff timed out')
            from vehicle_core.live_bay import apply
            apply(bridge.case,index)
            self.evidence['exit_change'] = dict(index=index,seq=bridge.gate_seq)
        self.evidence['settle_phase_ns'] = settle_ns
        self.evidence['settled_seq'] = bridge.sample['seq']
        if bridge.case.entry_distance:
            self.traverse('exit',bridge.case.nav_goal)
            if bridge.case.turn:
                from vehicle_core.slot import departure
                pivot, end = departure(bridge.model,bridge.case.nav_goal,bridge.case.turn)
                self.traverse('turn',pivot)
                self.traverse('depart',end)
        self.change_phase('done')
        if 'fleet' in bridge.case.settings and 'patrol' not in bridge.case.settings['fleet']:
            self.wait_fleet(lambda: bridge.sample['fleet_done'], 'fleet finish timeout')

    def patrol(self, visits):
        from vehicle_core.patrol import select_visit
        b = self.bridge
        results = self.evidence['visits'] = []
        for index, visit in enumerate(visits):
            if index:
                b.send('advance', visit=index)
                self.wait(lambda index=index: b.sample.get('visit') == index and b.sample['phase'] == 'ready'
                          and b.stopped(), 5, 'missing independent patrol handoff')
                select_visit(b.case, index)
                b.nav = b.own_goal = self.goal_handle = None
                b.route_after = b.sample['stamp_ns']
                b.guard.reset_direction()
                b.prepare_display()
                self.record('ready')
                self.wait_fleet(lambda: b.sample['dispatched'], 'shared destination occupied too long')
                if b.sample.get("alternate"):
                    require(index==3 and b.case.settings["fleet"].get("standby"),"unknown standby")
                    visit = b.case.settings["fleet"]["standby"]
                    b.case.settings.update(visit)
                    b.prepare_display()
                self.clear_costmaps()
            require(b.sample.get('visit') == index and b.sample['dispatched'], 'wrong patrol release')
            self.navigate()
            self.precise_stop()
            require(b.sample.get('visit') == index and b.sample.get('arrival') and b.stopped(),
                    'missing stop measurement')
            results.append(dict(index=index, target=visit['comparison']['target']['id'],
                                **{k:self.evidence[k] for k in ('nav_status','nav_error_code',
                                   'settled_seq','settle_phase_ns','goal_uuid',
                                   'costmaps_cleared_ns','post_clear_scan_ns') if k in self.evidence}))
        # Keep the shared clock, TF, obstacle scans and heartbeat alive while parked.
        while not b.sample['fleet_done']:
            require(rclpy.ok() and b.stopped(), 'parked vehicle unavailable')
            b.tick()

    def stop_and_cancel(self, reason):
        bridge = self.bridge
        if bridge.sample and bridge.wire and not bridge.wire.closed:
            try:
                if self.evidence.get('target_failure'):
                    bridge.send('target_failed',code=self.evidence['target_failure'])
                else:
                    bridge.send('abort', reason=reason)
            except OSError:
                pass  # A disconnected link independently latches stop in Isaac.
        if not rclpy.ok() or not bridge.cancel.service_is_ready():
            return False
        future = bridge.cancel.call_async(CancelGoal.Request())
        deadline = time.monotonic() + 2
        while rclpy.ok() and not future.done() and time.monotonic() < deadline:
            rclpy.spin_once(bridge, timeout_sec=0.02)
        response = future.result() if future.done() else None
        if response is None or bridge.active_goals - {bridge.own_goal}:
            return False
        canceling = {bytes(info.goal_id.uuid) for info in response.goals_canceling}
        if canceling - {bridge.own_goal}:
            return False
        bridge.pending_cancel.update(canceling)
        self.evidence['cancel_requested'] = [goal.hex() for goal in canceling]
        return (response.return_code == CancelGoal.Response.ERROR_NONE or
                (response.return_code == CancelGoal.Response.ERROR_REJECTED and
                 not response.goals_canceling and not bridge.active_goals))


def run_one(run_dir, owner, series_mode, previous_stop=None):
    case_hash = digest(run_dir / 'case.json')
    with (run_dir / 'ros_trial.started').open('x', encoding='utf-8') as lock:
        lock.write(case_hash + '\n')
    evidence = {'status': 'failed', 'case_sha256': case_hash, 'events': []}
    evidence['series'] = series_mode
    evidence['reused_nav2'] = bool(owner)
    start_wall = time.monotonic()
    bridge = trial = None
    try:
        case = verify_run(run_dir)
        if not owner:
            owner.append(Bridge(case,run_dir,case_hash))
        else:
            owner[0].next_run(case,run_dir,case_hash)
        bridge = owner[0]
        trial = Trial(bridge, evidence)
        trial.preflight()
        evidence['preflight_wall_s'] = time.monotonic()-start_wall
        if previous_stop is not None:
            evidence['handoff_wall_s'] = time.monotonic()-previous_stop
        visits = case.settings.get('fleet', {}).get('patrol')
        if visits:
            trial.patrol(visits)
        else:
            trial.navigate()
            trial.precise_stop()
        evidence['status'] = 'finished'
    except (Exception, KeyboardInterrupt) as exc:
        evidence['fault'] = f'{type(exc).__name__}: {exc}'
        if isinstance(exc,TargetFailure) and trial and 'comparison' in bridge.case.settings:
            evidence['target_failure'] = exc.code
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
            if bridge.mounted_evidence is not None:
                evidence['mounted_navigation'] = bridge.mounted_evidence
        write_json(run_dir / 'ros_trial.json', evidence)
        if bridge and bridge.wire:
            bridge.wire.close()
            bridge.wire = None
    return evidence['status']=='finished'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run',type=Path,required=True)
    parser.add_argument('--series-end')
    args = parser.parse_args(remove_ros_args()[1:])
    if os.environ.get('ROS_DISTRO') != 'jazzy':
        parser.exit(2,'ROS_DISTRO must be jazzy')
    run = args.run.resolve()
    owner = []
    rclpy.init()
    try:
        if not args.series_end:
            return 0 if run_one(run,owner,False) else 1
        from vehicle_core.batch import series, confirm_trial, wait_for
        root = run.parent
        groups = series(root)
        require(groups and groups[0][0]['run']==run.name and groups[0][-1]['run']==args.series_end,
                'changed or out-of-order series')
        previous_stop = None
        for row in groups[0]:
            folder = root/row['run']
            wait_for(root,folder/'io.sock',300)
            require(not (root/'halt.json').exists() and digest(folder/'manifest.json')==row['manifest'],
                    'halted or changed series member')
            finished = run_one(folder,owner,True,previous_stop)
            previous_stop = time.monotonic()
            isolated = confirm_trial(root,row)
            if not finished:
                require(isolated, 'unconfirmed target failure')
                # The old vehicle was locked and removed. The next trial must
                # cancel any remaining goals and prove stopped reset before moving.
                owner[0].isolated = True
            if owner[0].goals.get_subscription_count():
                owner[0].prepare_display()
                owner[0].observe(owner[0].sample['stamp_ns'])
        return 0
    finally:
        if owner:
            owner[0].close()
        if rclpy.ok():
            rclpy.shutdown()
