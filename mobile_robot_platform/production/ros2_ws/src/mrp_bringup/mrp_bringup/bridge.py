"""ROS 2 Jazzy messages and live preflight for the single local instance."""
from itertools import pairwise
from hashlib import sha256
from functools import lru_cache, partial
from math import atan2, cos, hypot, pi, radians, sin
import socket
import time

from action_msgs.msg import GoalStatus, GoalStatusArray
from action_msgs.srv import CancelGoal
from geometry_msgs.msg import Point, PoseStamped, TransformStamped, TwistStamped
from lifecycle_msgs.srv import GetState
from nav_msgs.msg import OccupancyGrid, Odometry, Path
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy,
                       qos_profile_action_status_default, qos_profile_sensor_data)

from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from std_msgs.msg import Float64MultiArray
from sensor_msgs.msg import Image, JointState, LaserScan, PointCloud2, PointField
from visualization_msgs.msg import Marker, MarkerArray
from tf2_ros import Buffer, StaticTransformBroadcaster, TransformBroadcaster, TransformException, TransformListener
from nav2_msgs.action import NavigateToPose

from .costmaps import Costmaps

from vehicle_core import mounted_navigation as mounted
from vehicle_core.course import COMMAND_TIMEOUT, DT, feedback_timeout, require
from vehicle_core.clearance import arrival_label
from vehicle_core.model import STOP, Pose, Twist, raw_pose, wrap
from vehicle_core.nav_config import NAV_PUBLISHER, NAV_TOPIC, NAV_TYPE, PLANNING_SCAN, SCENE_SCAN, separate_obstacles
from vehicle_core.traffic import forecast, vehicle_ranges
from vehicle_core.perception import SCAN_PERIOD_STEPS, SCAN_RANGE_MAX, SCAN_RANGE_MIN, project_rings
from vehicle_core.protocol import NANO, Wire, validate_sample
from vehicle_core.stability import AdaptiveGuard
from vehicle_core.travel import TravelLimiter
from vehicle_core.geometry import triangles
from vehicle_core.monitor import targets, preview
from vehicle_core.visual import goal_errors, map_parts, vehicle_color


# Publish the simulation clock explicitly on Jazzy.
qos_profile_clock = QoSProfile(
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
    history=HistoryPolicy.KEEP_LAST,
    depth=1)

LIVE_ACTION_STATES = (GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING, GoalStatus.STATUS_CANCELING)


@lru_cache(maxsize=128)
def panel_points(size,corner,wall,pattern,cylinder=False):
    if cylinder and not pattern:
        from vehicle_core.geometry import surface
        pts,faces = surface(size,True,corner,segments=8)
        return [Point(x=pts[k][0],y=pts[k][1],z=pts[k][2])
                for f in faces for j in range(1,len(f)-1) for k in (f[0],f[j],f[j+1])]
    return [Point(x=x,y=y,z=z) for x,y,z in triangles(size,cylinder=cylinder,corner=corner,wall=wall,pattern=pattern)]


def stamp_ns(stamp):
    return stamp.sec * NANO + stamp.nanosec


def stamp_at(stamp):
    return Time(nanoseconds=stamp).to_msg()


def set_yaw(quaternion, yaw):
    quaternion.z, quaternion.w = sin(yaw / 2), cos(yaw / 2)


def yaw_of(quaternion):
    return 2 * atan2(quaternion.z, quaternion.w)


def twist_values(twist):
    return [twist.linear.x, twist.linear.y, twist.linear.z, twist.angular.x, twist.angular.y, twist.angular.z]


class Bridge(Node):
    def __init__(self, case, run_dir, case_hash):
        super().__init__('trial')
        require(self.get_namespace() == '/' + case.robot, 'ROS namespace and course differ')
        require(self.get_parameter('use_sim_time').value is True, 'ROS nodes must use the Isaac clock')
        self.case, self.run_dir, self.case_hash = case, run_dir, case_hash
        self.model = case.model
        self.wire = None
        self.out_seq = 0
        self.sample = self.reset_sample = None
        self.feedback_timeout = feedback_timeout(case)
        self.sample_wall = self.heartbeat_wall = self.scan_wall = 0.0
        self.map_ok = False
        self.nav = None
        self._last_drive_stamp = 0
        self.route_after = 0
        self.isolated = False
        self.guard = AdaptiveGuard(case.settings)
        self.trail = []
        self.laser_gaps = ''
        self.timing = []
        self.window = None
        self.max_age = 0
        self.active_goals = set()
        self.goal_status_codes = {}
        self.pending_cancel = set()
        self.interface_wait = None
        self.own_goal = None
        self.action_feedback_wall = 0.0
        self.clock_owner = case.settings.get('fleet', {}).get('clock_owner', case.robot)
        self.clock = self.create_publisher(Clock, '/clock', qos_profile_clock) if self.clock_owner == case.robot else None
        self.odom = self.create_publisher(Odometry, 'odom', 10)
        self.mounts = mounted.sources(self.model, case.settings)
        self.mounted_evidence = mounted.evidence() if self.mounts else None
        self.mounted_publishers = {topic: self.create_publisher(LaserScan, topic, qos_profile_sensor_data)
                                   for topic in self.mounts}
        self.scan = None if self.mounts else self.create_publisher(LaserScan, 'scan', qos_profile_sensor_data)
        self.cost_scans = {topic: self.create_publisher(LaserScan, topic, qos_profile_sensor_data)
                           for topic in (SCENE_SCAN, PLANNING_SCAN)} if separate_obstacles(case.settings) else {}
        self.cloud = self.create_publisher(PointCloud2, 'obstacle_points', qos_profile_sensor_data)
        self.trace = self.create_publisher(Path, 'gt_path', 1)
        self.track = Path()
        self.track.header.frame_id = 'map'
        self.plan_observations = []
        self.preview = None
        self.create_subscription(Path, 'plan', self._observe_plan, qos_profile_sensor_data)
        self.scan_stamp = None
        self.scan_sequence = None
        self.joints = self.create_publisher(JointState, 'joint_states', qos_profile_sensor_data)
        self.dashboard = self.create_publisher(MarkerArray,'diagnostics_view',1)
        self.visuals = self.create_publisher(MarkerArray, 'vehicle_model', 1)
        self.prediction = self.create_publisher(MarkerArray, 'prediction', 1)
        self.tint = vehicle_color(case.settings)
        self.peers = self.create_publisher(MarkerArray, 'fleet_view', 1)
        self.next_visual_ns = 0
        self.tf = TransformBroadcaster(self)
        self.static_tf = StaticTransformBroadcaster(self)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self, spin_thread=False)
        self.steering_modes = []
        self.create_subscription(Float64MultiArray, 'terminal_steer_targets', self._steering_mode, 10)
        self.terminal_tracking = None
        if (case.settings.get('nav_tuning', {}).get('terminal_range_m')
                or case.settings.get('navigation', {}).get('controller') == 'nmpc'):
            self.create_subscription(PoseStamped, 'terminal_tracking_pose', self._terminal_pose, 10)
        self.action = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.cancel = self.create_client(CancelGoal, 'navigate_to_pose/_action/cancel_goal')
        self.lifecycle = {name: self.create_client(GetState, name + '/get_state') for name in (
            '/map_server', 'controller_server', 'planner_server', 'bt_navigator', NAV_PUBLISHER)}
        self.create_subscription(OccupancyGrid, '/map', self._check_map,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(TwistStamped, NAV_TOPIC, self._command, 1)
        self.create_subscription(GoalStatusArray, 'navigate_to_pose/_action/status', self._status,
                                 qos_profile_action_status_default)
        static = self._transform(case.frame('base_link'), case.frame('laser'), 0,
                                 float(self.model.center_x), float(self.model.center_y), float(self.model.scan_height), 0.0)
        identity = self._transform('map', case.frame('odom'), 0, 0.0, 0.0, 0.0, 0.0)
        transforms = [identity] if self.mounts else [identity, static]
        for topic, sensor in self.mounts.items():
            transforms.append(self._transform(case.frame('base_link'), case.frame(topic), 0,
                                              *map(float, sensor['origin']), radians(sensor['yaw_deg'])))
        self.image = None
        if case.settings.get('native_sensors',{}).get('rgb'):
            self.image = self.create_publisher(Image,'camera/front/image_raw',qos_profile_sensor_data)
            eye, quaternion = mounted.optical_frame(self.model)
            optical = self._transform(case.frame('base_link'),case.frame('front_optical'),0,*map(float,eye),0.)
            q = optical.transform.rotation
            q.x,q.y,q.z,q.w = quaternion
            transforms.append(optical)
        self.static_tf.sendTransform(transforms)
        self.goals = self.create_publisher(MarkerArray,'course_targets',1)
        self.prepare_display()

        self.costmaps = None
        try:
            self.costmaps = Costmaps()
            for layer in ('local', 'global'):
                self.create_subscription(OccupancyGrid, f'{layer}_costmap/costmap',
                    partial(self._observe_costmap, layer),
                    QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                               durability=DurabilityPolicy.VOLATILE))
        except Exception as exc:
            self.get_logger().warning(f'Costmap preview unavailable: {exc}')

    def _observe_costmap(self, layer, msg):
        if not self.sample or self.isolated or self.sample['phase'] == 'done':
            return
        stamp = stamp_ns(msg.header.stamp)
        earliest = max(1, self.route_after, self.sample['stamp_ns'] - 5 * NANO)
        if earliest <= stamp <= self.sample['stamp_ns'] + NANO // 10:
            self.costmaps.submit(layer, self.run_dir, self.case.robot, stamp, msg)

    def prepare_display(self):
        self.next_display = self.last_image = 0
        self.targets = targets(self.run_dir,self.case)

    def observe(self,stamp):
        if stamp<self.next_display:
            return
        self.next_display = stamp+NANO//10
        if self.image and self.image.get_subscription_count():
            try:
                frame = preview(self.run_dir,self.last_image)
                if frame and frame[0]<=stamp:
                    msg = Image()
                    self.last_image,msg.width,msg.height,msg.data = frame
                    msg.header.frame_id = self.case.frame('front_optical')
                    msg.header.stamp = stamp_at(self.last_image)
                    msg.encoding,msg.step = 'rgb8',3*msg.width
                    self.image.publish(msg)
            except Exception as exc:
                self.get_logger().warning('preview skipped: '+str(exc))
        if not self.goals.get_subscription_count():
            return
        colors = {'pending':(.28,.58,1.),'active':(1.,.74,.02),'passed':(.12,.9,.4),'failed':(1.,.15,.08)}
        array = MarkerArray()
        for name,pose,status in self.targets:
            for label in (False,True):
                m = Marker()
                m.id,m.ns = len(array.markers),'tasks'
                m.header.frame_id,m.header.stamp = 'map',stamp_at(stamp)
                m.type = Marker.TEXT_VIEW_FACING if label else Marker.ARROW
                m.pose.position.x,m.pose.position.y = float(pose.x),float(pose.y)
                m.pose.position.z = .35 if label else .07
                set_yaw(m.pose.orientation,pose.yaw)
                m.scale.x,m.scale.y,m.scale.z = .38,.085,.17 if label else .08
                m.color.r,m.color.g,m.color.b = colors[status]
                m.color.a = 1.
                m.text = str(name) if label else ''
                m.lifetime.sec = 1
                array.markers.append(m)
        self.goals.publish(array)

    def next_run(self, case, run_dir, case_hash):
        require(self.isolated or (self.sample['phase']=='done' and self.stopped()),
                'previous trial did not stop')
        self.isolated = False
        require(self.case.robot==case.robot and self.model==case.model,'incompatible warm restart')
        require(self.mounts == mounted.sources(case.model, case.settings), 'incompatible laser configuration')
        self.mounted_evidence = mounted.evidence() if self.mounts else None
        if self.costmaps:
            self.costmaps.reset()
        self.route_after = self.sample['stamp_ns']+1
        self.case,self.run_dir,self.case_hash = case,run_dir,case_hash
        self.out_seq = self.next_visual_ns = self.max_age = 0
        self.feedback_timeout = feedback_timeout(case)
        self.sample_wall = self.heartbeat_wall = self.action_feedback_wall = 0.
        self.nav = self.own_goal = self.sample = self.reset_sample = None
        self._last_drive_stamp = 0
        self.scan_stamp = self.scan_sequence = self.window = None
        self.scan_wall = 0.
        self.guard = AdaptiveGuard(case.settings)
        self.trail = []
        self.laser_gaps = ''
        self.timing,self.plan_observations = [],[]
        self.preview = None
        self.track.poses = []
        self.prepare_display()

    def _terminal_pose(self, msg):
        stamp = stamp_ns(msg.header.stamp)
        if (self.sample and self.sample['phase'] == 'nav' and self.terminal_tracking is None
                and msg.header.frame_id == self.case.frame('odom')
                and getattr(self, 'plan_start_ns', stamp+1) <= stamp <= self.sample['stamp_ns']):
            self.terminal_tracking = dict(start_ns=stamp, samples=0, overshoot_m=0., reverse_m=0.)

    def _steering_mode(self, msg):
        if self.sample and self.sample['phase'] == 'nav' and len(msg.data) == 7 and msg.data[-1] in (0, 1, 2):
            mode = ('nmpc', 'fine', 'mppi_fallback')[int(msg.data[-1])]
            if not self.steering_modes or self.steering_modes[-1]['mode'] != mode:
                self.steering_modes.append(dict(stamp_ns=self.sample['stamp_ns'], mode=mode))

    def begin_route(self):
        self.steering_modes = []
        self.terminal_tracking = None
        self.plan_route = getattr(self, 'plan_route', 0) + 1
        self.plan_start_ns = self.sample['stamp_ns']
        self.preview = TravelLimiter()

    def _observe_plan(self, msg):
        if not self.reset_sample or msg.header.frame_id != 'map' or not msg.poses:
            return
        stamp = stamp_ns(msg.header.stamp)
        if stamp < self.reset_sample['stamp_ns']:
            return
        points = [item.pose.position for item in msg.poses]
        if getattr(self,'preview',None) and stamp >= self.route_after:
            self.preview.plan(stamp, [(p.x,p.y) for p in points])
        length = sum(hypot(end.x - start.x, end.y - start.y) for start, end in pairwise(points))
        observation = dict(stamp_ns=stamp, poses=len(points), length_m=length)
        if getattr(self, 'plan_route', 0) and stamp >= self.plan_start_ns:
            observation.update(route=self.plan_route, start_ns=self.plan_start_ns,
                               available_ns=max(stamp, self.sample['stamp_ns']))
            # Bound the optional geometry in ros_trial.json; incomplete series are not scored.
            self.plan_point_count += len(points)
            if self.plan_point_count <= 100000:
                observation['xy'] = [[p.x, p.y] for p in points]
        self.plan_observations.append(observation)

    def _check_map(self, msg):
        grid = self.case.grid
        origin = msg.info.origin.position
        orientation = msg.info.origin.orientation
        valid = (msg.header.frame_id == 'map' and msg.info.width == grid.width and msg.info.height == grid.height
                       and abs(msg.info.resolution - grid.resolution) < 1e-7
                       and hypot(origin.x - grid.origin[0], origin.y - grid.origin[1]) < 1e-7
                       and abs(origin.z) < 1e-7 and abs(wrap(yaw_of(orientation))) < 1e-7
                       and max(abs(orientation.x), abs(orientation.y)) < 1e-7
                       and abs(orientation.w**2 + orientation.z**2 - 1.) < 1e-6
                       and bytes(value + 1 for value in msg.data) == grid.data)
        require(valid or not self.map_ok, 'shared map changed during trial')
        self.map_ok = valid

    def _command(self, msg):
        self.nav = stamp_ns(msg.header.stamp), twist_values(msg.twist)

    def _status(self, msg):
        self.goal_status_codes.update((bytes(item.goal_info.goal_id.uuid), item.status) for item in msg.status_list)
        # Status arrays are snapshots. Keep historical terminal codes for cancel confirmation only.
        self.active_goals = {bytes(item.goal_info.goal_id.uuid) for item in msg.status_list
                             if item.status in LIVE_ACTION_STATES}

    def action_feedback(self, feedback):
        if bytes(feedback.goal_id.uuid) == self.own_goal:
            self.action_feedback_wall = time.monotonic()

    def _transform(self, parent, child, stamp, x, y, z, yaw):
        msg = TransformStamped()
        msg.header.frame_id, msg.child_frame_id = parent, child
        msg.header.stamp = stamp_at(stamp)
        msg.transform.translation.x, msg.transform.translation.y, msg.transform.translation.z = x, y, z
        set_yaw(msg.transform.rotation, yaw)
        return msg

    def connect(self):
        candidate = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        try:
            candidate.connect(str(self.run_dir / 'io.sock'))
        except (FileNotFoundError, ConnectionRefusedError):
            candidate.close()
            return False
        except OSError:
            candidate.close()
            raise
        self.wire = Wire(candidate)
        self.sample_wall = time.monotonic()
        return True

    def send(self, kind, **fields):
        if kind == 'drive':
            fields['sent_wall_ns'] = time.monotonic_ns()
        self.out_seq += 1
        self.wire.send(dict(fields, kind=kind, seq=self.out_seq, ack_ns=self.sample['stamp_ns']))

    def _receive(self, sample):
        validate_sample(sample, self.model, self.case.settings.get('travel_policy'))
        from vehicle_core.physics import physical
        require(('physical' in sample)==physical(self.case.settings.get('vehicle',{})),
                '原车驱动反馈模式与试验配置不一致')
        if self.sample is None:
            require(sample['stamp_ns'] >= self.route_after,'simulation clock rewound between targets')
        if self.sample:
            require(sample['seq'] == self.sample['seq'] + 1, 'vehicle feedback sequence gap')
            delta = sample['stamp_ns'] - self.sample['stamp_ns']
            require(0 < delta <= 0.05 * NANO, 'simulation clock jumped or stalled')
        if self.sample and (sample['phase'] != self.sample['phase']
                            or sample.get('gate_index') != self.sample.get('gate_index')):
            self._last_drive_stamp = 0
        if self.sample and sample.get('gate_index')!=self.sample.get('gate_index'):
            self.gate_seq = sample['seq']
            if sample['phase']=='nav':
                self.guard.reset_direction()
        now = time.monotonic()
        if self.sample is not None:
            require(now - self.sample_wall <= self.feedback_timeout, 'late vehicle feedback')
        self.sample, self.sample_wall = sample, now
        scan_key = 'mounted_scan' if self.mounts else 'scan_rings'
        if self.mounts:
            require('scan_rings' not in sample, 'unexpected virtual scan in installed mode')
            if self.scan_sequence is None or sample['seq'] % SCAN_PERIOD_STEPS == 0:
                require(scan_key in sample, 'missing scheduled installed scan')
        if sample['reset']:
            self._last_drive_stamp = 0
            self.reset_sample = sample
            self.track.poses = []
            self.plan_observations.clear()
            self.plan_route = self.plan_point_count = 0
            require(scan_key in sample, 'reset requires a fresh obstacle scan')
        stamp = sample['stamp_ns']
        if self.window is None:
            self.window = stamp, self.sample_wall
        start, wall = self.window
        if self.sample_wall - wall >= 1.0:
            rtf = (stamp-start)/NANO/(self.sample_wall-wall)
            self.guard.observe(rtf)
            self.timing.append(dict(stamp_ns=stamp,rtf=rtf,max_cmd_age_ms=self.max_age/1e6,**self.guard.stats()))
            self.window = stamp, self.sample_wall
            self.max_age = 0
        if self.clock:
            msg = Clock()
            msg.clock = stamp_at(stamp)
            self.clock.publish(msg)
        pose = self.case.map_from_world.compose(raw_pose(sample))
        terminal = getattr(self, 'terminal_tracking', None)
        if terminal is not None and sample['phase'] in ('nav', 'nav_stop'):
            center = self.model.center(pose)
            along = self.case.nav_goal.inverse().compose(center).x
            terminal['overshoot_m'] = max(terminal['overshoot_m'], along)
            dt = (stamp - terminal.get('last_ns', stamp)) / NANO
            terminal['reverse_m'] += max(0., -sample['measured_vxyw'][0])*dt
            terminal['samples'] += 1
            terminal['last_ns'] = stamp
        tf = self._transform(self.case.frame('odom'), self.case.frame('base_link'), stamp, pose.x, pose.y, 0.0, pose.yaw)
        self.tf.sendTransform(tf)
        odom = Odometry()
        odom.header, odom.child_frame_id = tf.header, tf.child_frame_id
        odom.pose.pose.position.x, odom.pose.pose.position.y = pose.x, pose.y
        odom.pose.pose.orientation = tf.transform.rotation
        odom.twist.twist.linear.x, odom.twist.twist.linear.y, odom.twist.twist.angular.z = sample['measured_vxyw']
        self.odom.publish(odom)
        self._publish_joints(sample, stamp)
        self.observe(stamp)
        if self.scan_stamp is not None:
            require(stamp - self.scan_stamp <= round(2 * SCAN_PERIOD_STEPS * DT * NANO) + 1, 'obstacle scan stale')
            if sample['seq'] - self.scan_sequence >= SCAN_PERIOD_STEPS:
                require(scan_key in sample, 'missing scheduled obstacle scan')
        if scan_key in sample:
            if self.mounts:
                self._publish_mounted(sample[scan_key], stamp)
            else:
                self._publish_scan(sample[scan_key], stamp)
            self.scan_sequence = sample['seq']
            if 'fleet_view' in sample and self.peers.get_subscription_count():
                self._publish_fleet(sample['fleet_view'], stamp)
            if self.reset_sample:
                center = self.model.center(pose)
                self.trail.append((center.x,center.y,sample['phase']))
                if len(self.trail)>1200:
                    self.trail = self.trail[::2]+[self.trail[-1]]
                current = PoseStamped()
                current.header.frame_id, current.header.stamp = 'map', stamp_at(stamp)
                current.pose = odom.pose.pose
                self.track.header.stamp = current.header.stamp
                self.track.poses.append(current)
                if len(self.track.poses) > 600:
                    self.track.poses.pop(0)
                if self.trace.get_subscription_count():
                    self.trace.publish(self.track)

    def _publish_fleet(self, vehicles, stamp):
        array = MarkerArray()
        for name, state, pos_x, pos_y, yaw, length, width, height in vehicles:
            if state != 'parked':
                continue
            for label in (False, True):
                marker = Marker()
                marker.header.frame_id, marker.header.stamp = 'map', stamp_at(stamp)
                marker.ns, marker.id = name, int(label)
                marker.lifetime.nanosec = 500000000
                marker.type = Marker.TEXT_VIEW_FACING if label else Marker.CUBE
                marker.text = f'{name}  {state}'
                marker.pose.position.x, marker.pose.position.y = pos_x, pos_y
                marker.pose.position.z = height + 0.2 if label else height / 2
                set_yaw(marker.pose.orientation, yaw)
                marker.scale.x, marker.scale.y, marker.scale.z = length, width, 0.16 if label else float(height)
                marker.color.r, marker.color.g, marker.color.b = (0.0, 0.72, 0.57)
                marker.color.a = 1.0 if label else 0.75
                array.markers.append(marker)
        self.peers.publish(array)

    def _publish_joints(self, sample, stamp):
        message = JointState()
        message.header.stamp = stamp_at(stamp)
        names, positions, velocities = [], [], []
        for i, wheel in enumerate(self.model.wheels):
            names.append(wheel.name + '_drive')
            positions.append(sample['wheel_position_rad'][i])
            velocities.append(sample['wheel_rad_s'][i])
            if wheel.steer_rate:
                names.append(wheel.name + '_steer')
                positions.append(sample['steer_rad'][i])
                velocities.append(sample['steer_rad_s'][i])
        message.name, message.position, message.velocity = names, positions, velocities
        self.joints.publish(message)
        if stamp >= self.next_visual_ns or 'arrival_sha256' in sample:
            self.next_visual_ns = stamp + NANO // (4 if self.case.settings.get('low_rtf') else 10)
            if self.dashboard.get_subscription_count():
                self._diagnostics(sample,stamp)
            if self.visuals.get_subscription_count():
                self._publish_model(sample, stamp)
            if self.prediction.get_subscription_count():
                self._publish_prediction(sample, stamp)

    def _diagnostics(self,sample,stamp):
        from vehicle_core.slot import reference
        pose = self.case.map_from_world.compose(raw_pose(sample))
        c = self.model.center(pose)
        data = MarkerArray()
        def marker(kind):
            item = Marker()
            item.header.frame_id,item.header.stamp = 'map',stamp_at(stamp)
            item.ns,item.id,item.type = self.case.robot+'/diagnostics',len(data.markers),kind
            item.pose.orientation.w = 1.
            item.color.a = 1.
            item.lifetime.nanosec = 500000000
            data.markers.append(item)
            return item
        text = marker(Marker.TEXT_VIEW_FACING)
        text.pose.position = Point(x=c.x,y=c.y,z=self.model.envelope_height+.9)
        text.scale.z = .085
        warn = self.guard.oscillating
        text.color.r,text.color.g,text.color.b = (1.,.3,.1) if warn else (.4,1.,.9)
        mm,deg = goal_errors(self.model,pose,reference(self.case,sample['phase']))
        rtf = '-' if self.guard.rtf is None else f'{self.guard.rtf:.1%}'
        gaps = ' '.join(f'{k} min {v:.1f}mm' for k,v in sample.get('minimum_mm',{}).items())
        wheels = ' '.join(f'{v:+.1f}' for v in sample['wheel_rad_s'])
        steer = ' '.join(f'{v*180/pi:+.1f}' for v in sample['steer_rad']) if self.model.steering else '-'
        text.text = (f'{self.case.robot} {sample["phase"]} {mm:.1f}mm {deg:.2f}deg\n'
                     f'RTF {rtf} NAV x{self.guard.scale:.2f} {("OSC" if warn else "")} {gaps}\n'
                     f'wheel rad/s {wheels}  steer deg {steer}\n{self.laser_gaps}')
        line = marker(Marker.LINE_STRIP)
        line.scale.x = .018
        line.color.r,line.color.g,line.color.b = 1.,.67,.04
        margin = self.case.settings['clearance_m']['static']
        a,b,d,e = self.model.envelope
        for x,y in ((a-margin,b-margin),(d+margin,b-margin),(d+margin,e+margin),
                    (a-margin,e+margin),(a-margin,b-margin)):
            p = pose.compose(Pose(x,y,0.))
            line.points.append(Point(x=p.x,y=p.y,z=.05))
        colors = {'nav':(.15,.6,1.),'fine':(.95,.9,.3),'insert':(.1,1.,.45),'exit':(.65,.3,1.),
                  'turn':(1.,.3,.2),'depart':(1.,.55,.04)}
        for phase,color in colors.items():
            path = marker(Marker.LINE_LIST)
            path.scale.x = .025
            path.color.r,path.color.g,path.color.b = color
            for a,b in pairwise(self.trail):
                if b[2]==phase:
                    path.points.extend([Point(x=p[0],y=p[1],z=.065) for p in (a,b)])
            if not path.points:
                path.action = Marker.DELETE
        group = self.case.settings.get('fleet',{})
        if group.get('clock_owner')==self.case.robot:
            from vehicle_core.traffic import zone_box
            for kind in ('junction','lane'):
                shape = marker(Marker.LINE_LIST)
                shape.scale.x = .025
                shape.color.r,shape.color.g,shape.color.b = (1.,.4,.1) if kind=='junction' else (.2,.7,.95)
                for zone in group.get('zones',{}).values():
                    if not zone['kind'].startswith(kind):
                        continue
                    mid,a,b = zone_box(zone)
                    if hypot(mid.x-c.x,mid.y-c.y)>30+hypot(a,b):
                        continue
                    corners = [mid.compose(Pose(i*a,j*b,0)) for i,j in ((1,1),(-1,1),(-1,-1),(1,-1))]
                    for u,v in zip(corners,corners[1:]+corners[:1], strict=True):
                        shape.points.extend(Point(x=p.x,y=p.y,z=.03) for p in (u,v))
                if not shape.points:
                    shape.action = Marker.DELETE
        self.dashboard.publish(data)

    def _publish_model(self, sample, stamp):
        array = MarkerArray()
        pose = self.case.map_from_world.compose(raw_pose(sample))
        for part in map_parts(self.model, sample['wheel_position_rad'], sample['steer_rad'], pose, self.tint,
                              sample['caster_angles'],self.case.settings.get('visual_detail','compact' if
                              self.case.settings.get('low_rtf') else 'full')):
            marker = Marker()
            marker.header.frame_id = 'map'
            marker.header.stamp = stamp_at(stamp)
            marker.ns = self.case.robot + '/' + self.model.name
            marker.id = len(array.markers)
            marker.lifetime.nanosec = 500000000
            marker.type = Marker.SPHERE if part.sphere else Marker.CYLINDER if part.cylinder else Marker.CUBE
            point, orientation = marker.pose.position, marker.pose.orientation
            point.x, point.y, point.z = map(float, part.position)
            orientation.x, orientation.y, orientation.z, orientation.w = part.rotation
            marker.scale.x, marker.scale.y, marker.scale.z = map(float, part.size)
            if part.corner or part.pattern:
                marker.type = Marker.TRIANGLE_LIST
                marker.scale.x = marker.scale.y = marker.scale.z = 1.
                marker.points = panel_points(part.size,part.corner,part.wall,part.pattern,part.cylinder)
            marker.color.r, marker.color.g, marker.color.b = part.color
            marker.color.a = 1.0
            array.markers.append(marker)
        from vehicle_core.slot import reference
        active_goal = reference(self.case,sample['phase'])
        if self.case.turn:
            from vehicle_core.slot import departure
            pivot, end = departure(self.model,self.case.nav_goal,self.case.turn)
            for i, (a,b) in enumerate(((self.case.nav_goal,self.case.goal),(pivot,end))):
                line = Marker()
                line.header.frame_id, line.header.stamp = 'map', stamp_at(stamp)
                line.ns, line.type, line.id = self.case.robot+'/bay', Marker.ARROW, i
                line.pose.orientation.w = 1.
                line.scale.x, line.scale.y, line.scale.z = .025, .06, .06
                line.color.r, line.color.g, line.color.b = (0.,.9,1.) if not i else (1.,.6,.1)
                line.color.a = .95
                line.lifetime.nanosec = 500000000
                line.points = [Point(x=p.x,y=p.y,z=.04) for p in (a,b)]
                array.markers.append(line)
        mm, deg = goal_errors(self.model, pose, active_goal)
        center = self.model.center(pose)
        state = sample['phase']
        if sample.get('queued'):
            state = 'queued'
        elif 'alignment_world' in sample:
            state = 'aligning_wait' if sample['yielding'] else 'aligning'
        elif sample['yielding']:
            state = 'yield'
        label = Marker()
        label.header.frame_id, label.header.stamp = 'map', stamp_at(stamp)
        label.ns, label.type = self.case.robot + '/status', Marker.TEXT_VIEW_FACING
        label.pose.position.x, label.pose.position.y = center.x, center.y
        label.pose.position.z = self.model.envelope_height + self.model.bottom_z + .27
        label.pose.orientation.w = 1.
        label.scale.z = .13
        label.lifetime.nanosec = 500000000
        label.color.r, label.color.g, label.color.b = (
            (.76, .46, 1.) if state == 'aligning' else (1., .45, .05)
            if state in ('aligning_wait', 'yield', 'queued') else (.9, .95, 1.))
        label.color.a = 1.
        label.text = f'{self.case.robot}  {self.model.name}  {state}\n{mm:.2f} mm   {deg:.3f} deg'
        if sample.get('arrival'):
            label.text += '\n' + arrival_label(sample['arrival'])
        array.markers.append(label)
        self.visuals.publish(array)

    def _publish_prediction(self, sample, stamp):
        array = MarkerArray()
        pose = self.case.map_from_world.compose(raw_pose(sample))
        twist = Twist.from_vector(sample['drive_vxyw'])
        boxes = forecast(self.model, pose, twist)[4::4] if twist != STOP else []
        if 'alignment_world' in sample:
            x, y, yaw, hx, hy = sample['alignment_world']
            boxes = [(self.case.map_from_world.compose(Pose(x, y, yaw)), hx, hy)]
        for index in range(5):
            marker = Marker()
            marker.header.frame_id, marker.header.stamp = 'map', stamp_at(stamp)
            marker.ns, marker.id = self.case.robot + '/prediction', index
            marker.type = Marker.CUBE
            marker.pose.orientation.w = 1.
            if index >= len(boxes):
                marker.action = Marker.DELETE
            else:
                center, hx, hy = boxes[index]
                marker.pose.position.x, marker.pose.position.y, marker.pose.position.z = center.x, center.y, .04
                set_yaw(marker.pose.orientation, center.yaw)
                marker.scale.x, marker.scale.y, marker.scale.z = 2*hx, 2*hy, .035
                marker.color.r, marker.color.g, marker.color.b, marker.color.a = 1., .55, .03, .36
                marker.lifetime.nanosec = 500000000
            array.markers.append(marker)
        self.prediction.publish(array)

    def _update_preview(self, ranges):
        stamp = self.sample['stamp_ns']
        if self.dashboard.get_subscription_count():
            from vehicle_core.perception import face_ranges
            self.laser_gaps = 'scan mm '+' '.join(k+(' --' if v is None else f' {1000*v:.0f}')
                                                    for k,v in face_ranges(self.model,ranges).items())
        if getattr(self,'preview',None) and self.sample['phase'] == 'nav':
            base = self.case.map_from_world.compose(raw_pose(self.sample))
            vx, vy = self.sample['measured_vxyw'][:2]
            self.preview.update(stamp, base, hypot(vx, vy), self.model, ranges, direction=atan2(vy, vx))

    def _laser_message(self, frame, ranges, stamp):
        msg = LaserScan()
        msg.header.frame_id, msg.header.stamp = self.case.frame(frame), stamp_at(stamp)
        msg.angle_min = -pi
        msg.angle_increment = 2 * pi / len(ranges)
        msg.angle_max = msg.angle_min + (len(ranges) - 1) * msg.angle_increment
        msg.scan_time = (stamp-self.scan_stamp)/NANO if self.scan_stamp is not None else SCAN_PERIOD_STEPS * DT
        msg.range_min, msg.range_max = SCAN_RANGE_MIN, SCAN_RANGE_MAX
        msg.ranges = ranges
        return msg

    def _publish_mounted(self, frame, stamp):
        from vehicle_core.perception import mounted_hits
        scans = mounted.decode(self.model, self.mounts, frame, raw_pose(self.sample), stamp)
        if not stamp:
            # Validate a zero-clock startup sample, but never advertise it as fresh TF data.
            self.scan_stamp = 0
            return
        self._update_preview(mounted_hits(self.model, self.mounts, scans))
        for topic, ranges in scans.items():
            self.mounted_publishers[topic].publish(self._laser_message(topic, ranges, stamp))
        self.scan_stamp = stamp
        self.scan_wall = time.monotonic()
        record = self.mounted_evidence
        record['frames'] += 1
        record['first_stamp_ns'] = record['first_stamp_ns'] or stamp
        record['last_stamp_ns'] = stamp
        if self.costmaps:
            self.costmaps.submit('scans', self.run_dir, self.case.robot, stamp, scans)

    def _publish_scan(self, rings, stamp):
        cloud_requested = bool(self.cloud.get_subscription_count())
        ranges, points = project_rings(rings, self.model, cloud=cloud_requested)
        self._update_preview(ranges)
        msg = self._laser_message('laser', ranges, stamp)
        self.scan.publish(msg)
        for topic, publisher in self.cost_scans.items():
            projected = LaserScan(header=msg.header, angle_min=msg.angle_min, angle_max=msg.angle_max,
                                  angle_increment=msg.angle_increment, scan_time=msg.scan_time,
                                  range_min=msg.range_min, range_max=msg.range_max)
            projected.ranges = (project_rings(self.sample['scene_rings'], self.model, cloud=False)[0] if topic == SCENE_SCAN
                                else vehicle_ranges(self.case, self.sample))
            publisher.publish(projected)
        self.scan_stamp = stamp
        self.scan_wall = time.monotonic()
        if cloud_requested:
            cloud = PointCloud2()
            cloud.header = msg.header
            cloud.fields = [PointField(name=name, offset=index * 4, datatype=PointField.FLOAT32, count=1)
                            for index, name in enumerate(('x', 'y', 'z'))]
            cloud.height, cloud.width = 1, len(points) // 12
            cloud.point_step, cloud.row_step = 12, len(points)
            cloud.is_dense, cloud.data = True, points
            self.cloud.publish(cloud)

    def tick(self, drive=False):
        rclpy.spin_once(self, timeout_sec=0.005)
        if self.wire:
            require(time.monotonic() - self.sample_wall <= self.feedback_timeout, 'no new vehicle feedback')
            for sample in self.wire.poll():
                self._receive(sample)
            require(not self.wire.closed, 'Isaac link closed')
            now = time.monotonic()
            require(now - self.sample_wall <= self.feedback_timeout, 'no new vehicle feedback')
            if self.out_seq and now - self.heartbeat_wall >= 0.04:
                self.send('heartbeat')
                self.heartbeat_wall = now
            if drive:
                self._forward_nav()
        if self.own_goal is not None:
            require(not self.active_goals - {self.own_goal}, 'foreign NavigateToPose goal became active')

    def _forward_nav(self):
        command, self.nav = self.nav, None
        if command is None or self.sample['phase'] != 'nav':
            return
        stamp, values = command
        if 0 < stamp < max(self.route_after,self.sample['phase_stamp_ns']):
            return  # Old queues lose ownership at the hand-off barrier.
        if (self.clock is None and 0 < stamp - self.sample['stamp_ns'] <= .05 * NANO
                and stamp <= self.get_clock().now().nanoseconds):
            # The leader's clock can arrive before this vehicle's matching socket frame.
            self.nav = command
            return
        require(0 < stamp <= self.sample['stamp_ns'] and self.sample['stamp_ns'] - stamp <= COMMAND_TIMEOUT * NANO,
                'Nav2 command has a zero, future, or expired timestamp')
        self.max_age = max(self.max_age, self.sample['stamp_ns'] - stamp)
        # 慢 RTF 下 /clock 停走时 Nav2 会在同一仿真拍连发多条不同速度，
        # 协议把"同戳不同值"判为冲突锁停。同一 stamp 只保留首条非零指令；
        # 但停止指令必须始终放行，避免首条非零指令把后续 STOP 吞掉。
        command = self.model.twist(values)
        if stamp == self._last_drive_stamp and command != STOP:
            return
        self._last_drive_stamp = stamp
        if getattr(self,'preview',None):
            command = self.preview.bound(command)
        command = self.guard.filter(stamp, command)
        self.send('drive', phase='nav', source_ns=stamp, twist=command.components())

    def ready_interfaces(self):
        namespace = self.get_namespace()
        if any(('amcl' in name.lower() or 'slam' in name.lower()) and ns in (namespace, '/')
               for name, ns in self.get_node_names_and_namespaces()):
            raise ValueError('unexpected AMCL or SLAM node in the formal ROS domain')
        if not self.sample or not self.scan_wall:
            self.interface_wait = 'no validated vehicle scan'
            return False
        if not self.map_ok:
            self.interface_wait = 'no live /map with the prepared grid contents and frame'
            return False
        if not (self.action.server_is_ready() and self.cancel.service_is_ready()
                and all(client.service_is_ready() for client in self.lifecycle.values())):
            self.interface_wait = 'NavigateToPose or lifecycle services are unavailable'
            return False
        topics = {
            '/clock': ('rosgraph_msgs/msg/Clock', {'trial'}), '/map': ('nav_msgs/msg/OccupancyGrid', {'map_server'}),
            f'{namespace}/odom': ('nav_msgs/msg/Odometry', {'trial'}),
            f'{namespace}/joint_states': ('sensor_msgs/msg/JointState', {'trial'}),
            f'{namespace}/tf': ('tf2_msgs/msg/TFMessage', {'trial'}),
            f'{namespace}/tf_static': ('tf2_msgs/msg/TFMessage', {'trial'}),
            f'{namespace}/cmd_vel_nav': (NAV_TYPE, {'controller_server', 'behavior_server'}),
            f'{namespace}/cmd_vel_smoothed': (NAV_TYPE, {'velocity_smoother'}),
            f'{namespace}/{NAV_TOPIC}': (NAV_TYPE, {NAV_PUBLISHER}),
        }
        scan_topics = tuple(self.mounts) or ('scan', *self.cost_scans)
        for topic in scan_topics:
            topics[f'{namespace}/{topic}'] = ('sensor_msgs/msg/LaserScan', {'trial'})
        for topic, (msg_type, owners) in topics.items():
            endpoints = self.get_publishers_info_by_topic(topic)
            expected_namespace = '/' if topic == '/map' else namespace
            if topic == '/clock':
                expected_namespace = '/' + self.clock_owner
            actual = {(entry.node_name, entry.node_namespace, entry.topic_type) for entry in endpoints}
            # Jazzy creates a cmd_vel publisher per behavior. All other owners
            # must still have exactly one endpoint, even with identical node names.
            single = [entry.node_name for entry in endpoints
                      if not (topic == f'{namespace}/cmd_vel_nav' and entry.node_name == 'behavior_server')]
            if (actual != {(owner, expected_namespace, msg_type) for owner in owners}
                    or len(single) != len(set(single))):
                self.interface_wait = f'{topic}: expected {msg_type} from {sorted(owners)}, found {sorted(actual)}'
                return False
        # Legacy runs tolerate missing costmap discovery on some RMWs. Installed
        # lasers instead require both matching consumers and compatible sensor QoS.
        required = [('cmd_vel_nav', {'velocity_smoother'}), ('cmd_vel_smoothed', {NAV_PUBLISHER}),
                    ('odom', {'controller_server'}), ('tf', {'bt_navigator'}), ('tf_static', {'bt_navigator'})]
        if not self.mounts:
            required.append(('scan', {NAV_PUBLISHER}))
        for topic, expected in required:
            endpoints = self.get_subscriptions_info_by_topic(f'{namespace}/{topic}')
            seen = {entry.node_name for entry in endpoints}
            if not expected.issubset(seen):
                self.interface_wait = f'{namespace}/{topic}: missing subscribers {sorted(expected - seen)}'
                return False
        if self.mounts:
            expected = {(NAV_PUBLISHER, namespace), ('local_costmap', namespace+'/local_costmap'),
                        ('global_costmap', namespace+'/global_costmap')}
            for topic in self.mounts:
                endpoints = self.get_subscriptions_info_by_topic(f'{namespace}/{topic}')
                seen = {(e.node_name, e.node_namespace) for e in endpoints
                        if e.topic_type == 'sensor_msgs/msg/LaserScan'
                        and e.qos_profile.reliability == ReliabilityPolicy.BEST_EFFORT
                        and e.qos_profile.durability == DurabilityPolicy.VOLATILE}
                if not expected <= seen:
                    self.interface_wait = f'{namespace}/{topic}: missing installed scan consumers {sorted(expected-seen)}'
                    return False
            self.mounted_evidence['subscribers_matched'] = True
        ready = self.transforms_ready()
        self.interface_wait = None if ready else 'clock or map → odom → base_link → laser TF not ready'
        return ready

    def transforms_ready(self):
        try:
            world = self.tf_buffer.lookup_transform('map', self.case.frame('base_link'), Time())
            frames = self.mounts or {'laser': dict(origin=(self.model.center_x, self.model.center_y,
                                                           self.model.scan_height), yaw_deg=0)}
            for frame, sensor in frames.items():
                tf = self.tf_buffer.lookup_transform(self.case.frame('base_link'), self.case.frame(frame), Time())
                offset = tf.transform.translation
                q = tf.transform.rotation
                if not (all(mounted.close(v, expected) for v, expected in zip((offset.x, offset.y, offset.z), sensor['origin'], strict=True))
                        and mounted.close(q.x, 0.) and mounted.close(q.y, 0.)
                        and mounted.close(wrap(yaw_of(q)-radians(sensor['yaw_deg'])), 0.)):
                    return False
        except TransformException:
            return False
        stamp = stamp_ns(world.header.stamp)
        now = self.get_clock().now().nanoseconds
        lead = .05 * NANO if self.clock is None else 0
        if not (0 < stamp <= self.sample['stamp_ns'] and 0 < now <= self.sample['stamp_ns'] + lead
                and self.sample['stamp_ns'] - min(stamp, now) < 0.25 * NANO):
            return False
        if self.sample['phase'] == 'ready':
            expected = self.model.base(self.case.start)
            got = world.transform.translation
            if (stamp < self.sample['phase_stamp_ns'] or hypot(got.x - expected.x, got.y - expected.y) > 0.001
                    or abs(wrap(yaw_of(world.transform.rotation) - expected.yaw)) > 0.001):
                return False
        return True

    def stopped(self):
        from vehicle_core.joint_drive import stationary
        return tuple(self.sample['drive_vxyw']) == STOP.vector and stationary(self.sample)

    def map_signature(self):
        return sha256(self.case.grid.data).hexdigest()

    def close(self):
        if self.costmaps:
            self.costmaps.close()
        if self.wire:
            self.wire.close()
        self.destroy_node()
