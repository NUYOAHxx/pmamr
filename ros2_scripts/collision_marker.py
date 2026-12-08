#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
碰撞事件可视化：订阅 /amr/collision_event（Isaac 扩展 ContactSensor 上升沿），
在 /collision_marker 发布：
1. 红色半透明警示框——碰撞后 2 秒内套在车身位置（/amr/true_pose，map 系）
2. 常驻文本——累计碰撞次数（transient local，后开 RViz 也能看到）

"""

import copy
import time
import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
from builtin_interfaces.msg import Time
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String
from rosgraph_msgs.msg import Clock
from visualization_msgs.msg import Marker, MarkerArray

FLASH_SEC = 2.0  # 警示框显示时长
BOX = (0.90, 0.70, 0.90)  # 警示框尺寸，略大于车身包络 0.728×0.499×0.554
CLOCK_WATCHDOG_SEC = 90.0  # /clock 断流看门狗（墙钟）：收到过 /clock 后断流超此时长判 sim 已死


class CollisionMarker(Node):
    def __init__(self):
        super().__init__("collision_marker")
        self.count = 0
        self.flash_until = 0.0
        self.last_pose: PoseStamped | None = None
        self.last_event_info = ""
        self._last_clock_sec: int | None = None
        self._last_clock_wall: float | None = None

        self.create_timer(10.0, self._clock_watchdog)

        marker_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.pub = self.create_publisher(MarkerArray, "/collision_marker", marker_qos)
        self.create_subscription(String, "/amr/collision_event", self.on_event, 10)
        self.create_subscription(PoseStamped, "/amr/true_pose", self.on_pose, 10)
        # /clock 通常为 Best Effort，使用 sensor_data QoS 避免收不到消息
        self.create_subscription(Clock, "/clock", self.on_clock, qos_profile_sensor_data)
        self.create_timer(0.1, self.tick)

    def on_clock(self, msg: Clock):
        if self._last_clock_sec is not None and msg.clock.sec < self._last_clock_sec:
            self.count = 0
            self.flash_until = 0.0
            self.last_event_info = ""
            self.get_logger().info("检测到 /clock 倒退（sim 已重启），碰撞计数归零")
        self._last_clock_sec = msg.clock.sec
        self._last_clock_wall = time.monotonic()

    def _clock_watchdog(self):
        """
        收到过 /clock 后断流超时 = sim 已死：
        清掉 transient_local 常驻标记（否则计数文本会锁死在 RViz 里）再退出。
        """
        if (
            self._last_clock_wall is not None
            and time.monotonic() - self._last_clock_wall > CLOCK_WATCHDOG_SEC
        ):
            self.get_logger().info(
                f"/clock 断流超 {CLOCK_WATCHDOG_SEC:.0f}s（sim 已关闭），清标记退出"
            )
            arr = MarkerArray()
            m = Marker()
            m.action = Marker.DELETEALL
            arr.markers.append(m)
            self.pub.publish(arr)
            # 给底层 DDS 一点时间发出 DELETEALL 消息再退出
            time.sleep(0.1)
            raise SystemExit(0)

    def on_event(self, msg: String):
        self.count += 1
        self.last_event_info = msg.data
        self.flash_until = time.monotonic() + FLASH_SEC
        self.get_logger().info(f"碰撞 #{self.count}: {msg.data}")

    def on_pose(self, msg: PoseStamped):
        self.last_pose = msg

    def tick(self):
        arr = MarkerArray()
        frame = "map"
        stamp = self._stamp()

        # 1. 常驻累计计数（id=0）
        t = Marker()
        t.header.frame_id = frame
        t.header.stamp = stamp
        t.ns = "collision_count"
        t.id = 0
        t.type = Marker.TEXT_VIEW_FACING
        if self.last_pose is not None:
            t.action = Marker.ADD
            t.scale.z = 0.18
            t.color.r, t.color.g, t.color.b, t.color.a = 1.0, 0.2, 0.2, 1.0
            t.pose.position.x = self.last_pose.pose.position.x
            t.pose.position.y = self.last_pose.pose.position.y
            t.pose.position.z = 1.05
            t.pose.orientation.w = 1.0  # 规范四元数，消除 RViz 警告
            suffix = f" ({self.last_event_info})" if self.last_event_info else ""
            t.text = f"COLLISION x{self.count}{suffix}"
        else:
            t.action = Marker.DELETE
        arr.markers.append(t)

        # 2. 碰撞警示框（id=1）
        b = Marker()
        b.header.frame_id = frame
        b.header.stamp = stamp
        b.ns = "collision_flash"
        b.id = 1
        b.type = Marker.CUBE
        if time.monotonic() < self.flash_until and self.last_pose is not None:
            b.action = Marker.ADD
            b.lifetime = Duration(seconds=FLASH_SEC).to_msg()
            b.pose = copy.deepcopy(self.last_pose.pose)  # 深拷贝，防止污染原始 pose
            b.pose.position.z = BOX[2] / 2.0
            b.scale.x, b.scale.y, b.scale.z = BOX
            b.color.r, b.color.g, b.color.b, b.color.a = 1.0, 0.1, 0.1, 0.45
        else:
            b.action = Marker.DELETE
        arr.markers.append(b)

        self.pub.publish(arr)

    def _stamp(self) -> Time:
        if self.last_pose is not None:
            return self.last_pose.header.stamp
        return Time()


def main():
    rclpy.init()
    node = CollisionMarker()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
