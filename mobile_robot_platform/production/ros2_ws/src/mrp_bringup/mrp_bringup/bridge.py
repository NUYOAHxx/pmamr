"""ROS 2 Jazzy messages and live preflight for the single local instance."""
from hashlib import sha256
from math import atan2, cos, hypot, inf, isfinite, pi, sin
import socket
import time

from action_msgs.msg import GoalStatus, GoalStatusArray
from action_msgs.srv import CancelGoal
from geometry_msgs.msg import TransformStamped, TwistStamped
from lifecycle_msgs.srv import GetState
from nav_msgs.msg import OccupancyGrid, Odometry
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, QoSProfile, qos_profile_action_status_default,
                       qos_profile_clock, qos_profile_sensor_data)
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState, LaserScan
from tf2_ros import Buffer, StaticTransformBroadcaster, TransformBroadcaster, TransformException, TransformListener
from nav2_msgs.action import NavigateToPose

from vehicle_core.course import COMMAND_TIMEOUT, FEEDBACK_TIMEOUT, require
from vehicle_core.model import STOP, raw_pose, wrap
from vehicle_core.nav_config import NAV_PUBLISHER, NAV_TOPIC, NAV_TYPE
from vehicle_core.protocol import NANO, Wire, validate_sample


LIVE_ACTION_STATES = (GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING, GoalStatus.STATUS_CANCELING)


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
        self.active_goals = set()
        self.goal_status_codes = {}
        self.interface_wait = None
        self.own_goal = None
        self.action_feedback_wall = 0.0
        self.clock = self.create_publisher(Clock, '/clock', qos_profile_clock)
        self.odom = self.create_publisher(Odometry, 'odom', 10)
        self.scan = self.create_publisher(LaserScan, 'scan', qos_profile_sensor_data)
        self.joints = self.create_publisher(JointState, 'joint_states', qos_profile_sensor_data)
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
        self.create_subscription(TwistStamped, NAV_TOPIC, self._command, 10)
        self.create_subscription(GoalStatusArray, 'navigate_to_pose/_action/status', self._status,
                                 qos_profile_action_status_default)
        static = self._transform(case.frame('base_link'), case.frame('laser'), 0,
                                 float(self.model.center_x), float(self.model.center_y), float(self.model.scan_height), 0.0)
        identity = self._transform('map', case.frame('odom'), 0, 0.0, 0.0, 0.0, 0.0)
        self.static_tf.sendTransform([identity, static])

    def _check_map(self, msg):
        grid = self.case.grid
        origin = msg.info.origin.position
        orientation = msg.info.origin.orientation
        self.map_ok = (msg.header.frame_id == 'map' and msg.info.width == grid.width and msg.info.height == grid.height
                       and abs(msg.info.resolution - grid.resolution) < 1e-7
                       and hypot(origin.x - grid.origin[0], origin.y - grid.origin[1]) < 1e-7
                       and abs(origin.z) < 1e-7 and abs(wrap(yaw_of(orientation))) < 1e-7
                       and max(abs(orientation.x), abs(orientation.y)) < 1e-7
                       and bytes(value + 1 for value in msg.data) == grid.data)

    def _command(self, msg):
        self.nav = stamp_ns(msg.header.stamp), twist_values(msg.twist)

    def _status(self, msg):
        self.goal_status_codes.update((bytes(item.goal_info.goal_id.uuid), item.status) for item in msg.status_list)
        self.active_goals = {key for key, status in self.goal_status_codes.items() if status in LIVE_ACTION_STATES}

    def action_feedback(self, feedback):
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
        stamp = sample['stamp_ns']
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
        if 'scan' in sample:
            self._publish_scan(sample['scan'], stamp)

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

    def _publish_scan(self, ranges, stamp):
        require(len(ranges) == 360 and all(value is None or isfinite(value) and 0.03 <= value <= 12.0
                                          for value in ranges), 'invalid PhysX scan feedback')
        msg = LaserScan()
        msg.header.frame_id, msg.header.stamp = self.case.frame('laser'), stamp_at(stamp)
        msg.angle_min = -pi
        msg.angle_increment = 2 * pi / len(ranges)
        msg.angle_max = msg.angle_min + (len(ranges) - 1) * msg.angle_increment
        msg.scan_time = 0.1
        msg.range_min, msg.range_max = 0.03, 12.0
        msg.ranges = [inf if value is None else value for value in ranges]
        self.scan.publish(msg)
        self.scan_wall = time.monotonic()

    def tick(self, drive=False):
        rclpy.spin_once(self, timeout_sec=0.005)
        if self.wire:
            for sample in self.wire.poll():
                self._receive(sample)
            require(not self.wire.closed, 'Isaac link closed')
            now = time.monotonic()
            require(now - self.sample_wall <= FEEDBACK_TIMEOUT, 'no new vehicle feedback')
            if self.out_seq and now - self.heartbeat_wall >= 0.04:
                self.send('heartbeat')
                self.heartbeat_wall = now
            if self.out_seq and self.scan_wall:
                require(now - self.scan_wall <= FEEDBACK_TIMEOUT, 'PhysX LaserScan feedback lost')
            if drive:
                self._forward_nav()
        if self.own_goal is not None:
            require(not self.active_goals - {self.own_goal}, 'foreign NavigateToPose goal became active')

    def _forward_nav(self):
        command, self.nav = self.nav, None
        if command is None or self.sample['phase'] != 'nav':
            return
        stamp, values = command
        if 0 < stamp < self.sample['phase_stamp_ns']:
            return  # Old queues lose ownership at the hand-off barrier.
        require(0 < stamp <= self.sample['stamp_ns'] and self.sample['stamp_ns'] - stamp <= COMMAND_TIMEOUT * NANO,
                'Nav2 command has a zero, future, or expired timestamp')
        self.model.twist(values)
        self.send('drive', phase='nav', source_ns=stamp, twist=values)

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
        for topic, (msg_type, owners) in topics.items():
            endpoints = self.get_publishers_info_by_topic(topic)
            expected_namespace = '/' if topic == '/map' else namespace
            actual = {(entry.node_name, entry.node_namespace, entry.topic_type) for entry in endpoints}
            if actual != {(owner, expected_namespace, msg_type) for owner in owners} or len(endpoints) != len(owners):
                self.interface_wait = f'{topic}: expected {msg_type} from {sorted(owners)}, found {sorted(actual)}'
                return False
        for topic, expected in (('cmd_vel_nav', {'velocity_smoother'}), ('cmd_vel_smoothed', {NAV_PUBLISHER}),
                                ('odom', {'controller_server'}), ('scan', {'local_costmap', 'global_costmap', NAV_PUBLISHER}),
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
        if not (0 < stamp <= self.sample['stamp_ns'] and 0 < now <= self.sample['stamp_ns']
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
