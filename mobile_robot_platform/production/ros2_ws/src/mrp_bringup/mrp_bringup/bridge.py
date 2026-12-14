"""ROS 2 Jazzy messages and live preflight for the single local instance."""
from hashlib import sha256
from functools import lru_cache
from math import atan2, cos, hypot, pi, sin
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
from rclpy.qos import (DurabilityPolicy, QoSProfile, qos_profile_action_status_default,
                       qos_profile_clock, qos_profile_sensor_data)
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState, LaserScan, PointCloud2, PointField
from visualization_msgs.msg import Marker, MarkerArray
from tf2_ros import Buffer, StaticTransformBroadcaster, TransformBroadcaster, TransformException, TransformListener
from nav2_msgs.action import NavigateToPose

from vehicle_core.course import COMMAND_TIMEOUT, DT, FEEDBACK_TIMEOUT, require
from vehicle_core.clearance import arrival_label
from vehicle_core.model import STOP, Pose, Twist, raw_pose, wrap
from vehicle_core.nav_config import NAV_PUBLISHER, NAV_TOPIC, NAV_TYPE, PLANNING_SCAN, SCENE_SCAN, separate_obstacles
from vehicle_core.traffic import forecast, vehicle_ranges
from vehicle_core.perception import SCAN_PERIOD_STEPS, SCAN_RANGE_MAX, SCAN_RANGE_MIN, project_rings
from vehicle_core.protocol import NANO, Wire, validate_sample
from vehicle_core.stability import DirectionGuard
from vehicle_core.geometry import triangles
from vehicle_core.visual import goal_errors, map_parts, vehicle_color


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
        self.sample_wall = self.heartbeat_wall = self.scan_wall = 0.0
        self.map_ok = False
        self.nav = None
        self.route_after = 0
        self.guard = DirectionGuard(case.settings['reversal_confirm_s'])
        self.timing = []
        self.window = None
        self.max_age = 0
        self.active_goals = set()
        self.goal_status_codes = {}
        self.interface_wait = None
        self.own_goal = None
        self.action_feedback_wall = 0.0
        self.clock_owner = case.settings.get('fleet', {}).get('clock_owner', case.robot)
        self.clock = self.create_publisher(Clock, '/clock', qos_profile_clock) if self.clock_owner == case.robot else None
        self.odom = self.create_publisher(Odometry, 'odom', 10)
        self.scan = self.create_publisher(LaserScan, 'scan', qos_profile_sensor_data)
        self.cost_scans = {topic: self.create_publisher(LaserScan, topic, qos_profile_sensor_data)
                           for topic in (SCENE_SCAN, PLANNING_SCAN)} if separate_obstacles(case.settings) else {}
        self.cloud = self.create_publisher(PointCloud2, 'obstacle_points', qos_profile_sensor_data)
        self.trace = self.create_publisher(Path, 'gt_path', 1)
        self.track = Path()
        self.track.header.frame_id = 'map'
        self.plan_observations = []
        self.create_subscription(Path, 'plan', self._observe_plan, qos_profile_sensor_data)
        self.scan_stamp = None
        self.scan_sequence = None
        self.joints = self.create_publisher(JointState, 'joint_states', qos_profile_sensor_data)
        self.visuals = self.create_publisher(MarkerArray, 'vehicle_model', 1)
        self.prediction = self.create_publisher(MarkerArray, 'prediction', 1)
        self.tint = vehicle_color(case.settings)
        self.peers = self.create_publisher(MarkerArray, 'fleet_view', 1)
        self.next_visual_ns = 0
        self.tf = TransformBroadcaster(self)
        self.static_tf = StaticTransformBroadcaster(self)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self, spin_thread=False)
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
        self.static_tf.sendTransform([identity, static])

    def _observe_plan(self, msg):
        if not self.reset_sample or msg.header.frame_id != 'map' or not msg.poses:
            return
        stamp = stamp_ns(msg.header.stamp)
        if stamp < self.reset_sample['stamp_ns']:
            return
        points = [item.pose.position for item in msg.poses]
        length = sum(hypot(end.x - start.x, end.y - start.y) for start, end in zip(points, points[1:]))
        self.plan_observations.append({'stamp_ns': stamp, 'poses': len(points), 'length_m': length})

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
        validate_sample(sample, self.model)
        if self.sample:
            require(sample['seq'] == self.sample['seq'] + 1, 'vehicle feedback sequence gap')
            delta = sample['stamp_ns'] - self.sample['stamp_ns']
            require(0 < delta <= 0.05 * NANO, 'simulation clock jumped or stalled')
        self.sample, self.sample_wall = sample, time.monotonic()
        if sample['reset']:
            self.reset_sample = sample
            self.track.poses = []
            self.plan_observations.clear()
            require('scan_rings' in sample, 'reset requires a fresh obstacle scan')
        stamp = sample['stamp_ns']
        if self.window is None:
            self.window = stamp, self.sample_wall
        start, wall = self.window
        if self.sample_wall - wall >= 1.0:
            self.timing.append(dict(stamp_ns=stamp, rtf=(stamp-start)/NANO/(self.sample_wall-wall),
                                    max_cmd_age_ms=self.max_age / 1e6, reversal_brakes=self.guard.brakes,
                                    confirmed_reversals=self.guard.reversals))
            self.window = stamp, self.sample_wall
            self.max_age = 0
        if self.clock:
            msg = Clock()
            msg.clock = stamp_at(stamp)
            self.clock.publish(msg)
        pose = self.case.map_from_world.compose(raw_pose(sample))
        tf = self._transform(self.case.frame('odom'), self.case.frame('base_link'), stamp, pose.x, pose.y, 0.0, pose.yaw)
        self.tf.sendTransform(tf)
        odom = Odometry()
        odom.header, odom.child_frame_id = tf.header, tf.child_frame_id
        odom.pose.pose.position.x, odom.pose.pose.position.y = pose.x, pose.y
        odom.pose.pose.orientation = tf.transform.rotation
        odom.twist.twist.linear.x, odom.twist.twist.linear.y, odom.twist.twist.angular.z = sample['measured_vxyw']
        self.odom.publish(odom)
        self._publish_joints(sample, stamp)
        if self.scan_stamp is not None:
            require(stamp - self.scan_stamp <= round(2 * SCAN_PERIOD_STEPS * DT * NANO) + 1, 'obstacle scan stale')
            if sample['seq'] - self.scan_sequence >= SCAN_PERIOD_STEPS:
                require('scan_rings' in sample, 'missing scheduled obstacle scan')
        if 'scan_rings' in sample:
            self._publish_scan(sample['scan_rings'], stamp)
            self.scan_sequence = sample['seq']
            if 'fleet_view' in sample and self.peers.get_subscription_count():
                self._publish_fleet(sample['fleet_view'], stamp)
            if self.reset_sample:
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
            if self.visuals.get_subscription_count():
                self._publish_model(sample, stamp)
            if self.prediction.get_subscription_count():
                self._publish_prediction(sample, stamp)

    def _publish_model(self, sample, stamp):
        array = MarkerArray()
        pose = self.case.map_from_world.compose(raw_pose(sample))
        for part in map_parts(self.model, sample['wheel_position_rad'], sample['steer_rad'], pose, self.tint, sample['caster_angles']):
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
        mm, deg = goal_errors(self.model, pose, self.case.goal)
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

    def _publish_scan(self, rings, stamp):
        cloud_requested = bool(self.cloud.get_subscription_count())
        ranges, points = project_rings(rings, self.model, cloud=cloud_requested)
        msg = LaserScan()
        msg.header.frame_id, msg.header.stamp = self.case.frame('laser'), stamp_at(stamp)
        msg.angle_min = -pi
        msg.angle_increment = 2 * pi / len(ranges)
        msg.angle_max = msg.angle_min + (len(ranges) - 1) * msg.angle_increment
        msg.scan_time = (stamp-self.scan_stamp)/NANO if self.scan_stamp is not None else SCAN_PERIOD_STEPS * DT
        msg.range_min, msg.range_max = SCAN_RANGE_MIN, SCAN_RANGE_MAX
        msg.ranges = ranges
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
            require(time.monotonic() - self.sample_wall <= FEEDBACK_TIMEOUT, 'no new vehicle feedback')
            for sample in self.wire.poll():
                self._receive(sample)
            require(not self.wire.closed, 'Isaac link closed')
            now = time.monotonic()
            require(now - self.sample_wall <= FEEDBACK_TIMEOUT, 'no new vehicle feedback')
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
        command = self.guard.filter(stamp, self.model.twist(values))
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
            f'{namespace}/scan': ('sensor_msgs/msg/LaserScan', {'trial'}),
            f'{namespace}/joint_states': ('sensor_msgs/msg/JointState', {'trial'}),
            f'{namespace}/tf': ('tf2_msgs/msg/TFMessage', {'trial'}),
            f'{namespace}/tf_static': ('tf2_msgs/msg/TFMessage', {'trial'}),
            f'{namespace}/cmd_vel_nav': (NAV_TYPE, {'controller_server', 'behavior_server'}),
            f'{namespace}/cmd_vel_smoothed': (NAV_TYPE, {'velocity_smoother'}),
            f'{namespace}/{NAV_TOPIC}': (NAV_TYPE, {NAV_PUBLISHER}),
        }
        costmap_scans = tuple(self.cost_scans) or ('scan',)
        for topic in costmap_scans:
            topics[f'{namespace}/{topic}'] = ('sensor_msgs/msg/LaserScan', {'trial'})
        for topic, (msg_type, owners) in topics.items():
            endpoints = self.get_publishers_info_by_topic(topic)
            expected_namespace = '/' if topic == '/map' else namespace
            if topic == '/clock':
                expected_namespace = '/' + self.clock_owner
            actual = {(entry.node_name, entry.node_namespace, entry.topic_type) for entry in endpoints}
            if actual != {(owner, expected_namespace, msg_type) for owner in owners} or len(endpoints) != len(owners):
                self.interface_wait = f'{topic}: expected {msg_type} from {sorted(owners)}, found {sorted(actual)}'
                return False
        for topic, expected in (('cmd_vel_nav', {'velocity_smoother'}), ('cmd_vel_smoothed', {NAV_PUBLISHER}),
                                ('odom', {'controller_server'}), ('scan', {NAV_PUBLISHER}),
                                *((topic, {'local_costmap', 'global_costmap'}) for topic in costmap_scans),
                                ('tf', {'bt_navigator'}), ('tf_static', {'bt_navigator'})):
            endpoints = self.get_subscriptions_info_by_topic(f'{namespace}/{topic}')
            seen = {entry.node_name for entry in endpoints}
            if not expected.issubset(seen):
                self.interface_wait = f'{namespace}/{topic}: missing subscribers {sorted(expected - seen)}'
                return False
        ready = self.transforms_ready()
        self.interface_wait = None if ready else 'clock or map → odom → base_link → laser TF not ready'
        return ready

    def transforms_ready(self):
        try:
            world = self.tf_buffer.lookup_transform('map', self.case.frame('base_link'), Time())
            laser = self.tf_buffer.lookup_transform(self.case.frame('base_link'), self.case.frame('laser'), Time())
        except TransformException:
            return False
        stamp = stamp_ns(world.header.stamp)
        now = self.get_clock().now().nanoseconds
        lead = .05 * NANO if self.clock is None else 0
        if not (0 < stamp <= self.sample['stamp_ns'] and 0 < now <= self.sample['stamp_ns'] + lead
                and self.sample['stamp_ns'] - min(stamp, now) < 0.25 * NANO):
            return False
        offset = laser.transform.translation
        if (abs(offset.x - self.model.center_x) > 1e-7 or abs(offset.y - self.model.center_y) > 1e-7
                or abs(offset.z - self.model.scan_height) > 1e-7):
            return False
        if self.sample['phase'] == 'ready':
            expected = self.model.base(self.case.start)
            got = world.transform.translation
            if (stamp < self.sample['phase_stamp_ns'] or hypot(got.x - expected.x, got.y - expected.y) > 0.001
                    or abs(wrap(yaw_of(world.transform.rotation) - expected.yaw)) > 0.001):
                return False
        return True

    def stopped(self):
        return tuple(self.sample['drive_vxyw']) == STOP.vector and all(
            abs(value) <= 1e-7 for key in ('measured_vxyw', 'steer_rad_s', 'wheel_rad_s') for value in self.sample[key])

    def map_signature(self):
        return sha256(self.case.grid.data).hexdigest()

    def close(self):
        if self.wire:
            self.wire.close()
        self.destroy_node()
