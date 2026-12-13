#!/usr/bin/env python3
"""Only publisher of clock, GT localization, odometry and laser data."""
import json
import math
import socket
import sys
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String, UInt64
from std_srvs.srv import Trigger, SetBool
from tf2_ros import TransformBroadcaster, StaticTransformBroadcaster

ZERO = (0., 0., 0.)


def transform(parent, child, stamp, x=0., y=0., yaw=0., z=0.):
    t = TransformStamped()
    t.header.frame_id, t.child_frame_id, t.header.stamp = parent, child, stamp
    t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = x, y, z
    t.transform.rotation.z, t.transform.rotation.w = math.sin(yaw/2), math.cos(yaw/2)
    return t


class Bridge(Node):
    def __init__(self, root, model, conn):
        super().__init__("warehouse_bridge")
        from core.config import load_manifest
        self.cfg = load_manifest(f"config/warehouse_01/{model}.json", root=root)
        self.conn, self.stream, self.model = conn, conn.makefile("rb"), model
        self.clock = self.create_publisher(Clock, "/clock", 10)
        self.gt = self.create_publisher(String, "/gt_raw", 100)
        self.odom = self.create_publisher(Odometry, "/odom", 10)
        self.laser = self.create_publisher(LaserScan, "/scan", 5)
        self.tf = TransformBroadcaster(self)
        self.fixed = StaticTransformBroadcaster(self)
        stamp = Time().to_msg()
        self.fixed.sendTransform([transform("map", "odom", stamp),
                                  transform("base_link", "laser", stamp, z=0.1)])
        self.seq = self.ns = self.epoch = 0
        self.enabled = False
        self.cmd, self.fault, self.sub = ZERO, None, None
        self.beat = self.received = 0.
        self.create_service(Trigger, "/warehouse/reset", self.reset)
        self.create_service(SetBool, "/warehouse/enable", self.enable)
        self.create_subscription(UInt64, "/warehouse/lease", self.renew, 1)

    def renew(self, msg):
        if msg.data == self.epoch:
            self.beat = time.monotonic()

    def stop(self, reason=None):
        self.enabled, self.cmd = False, ZERO
        if reason:
            self.fault = reason
            self.get_logger().error(reason)
        if self.sub is not None:
            self.destroy_subscription(self.sub)
            self.sub = None

    def command(self, msg):
        xyz = msg.linear.x, msg.linear.y, msg.angular.z
        if not self.enabled:
            return
        if (not all(map(math.isfinite, xyz)) or msg.linear.z or msg.angular.x or msg.angular.y
                or (self.cfg.vehicle.drive == "diff" and xyz[1])):
            self.stop("invalid chassis command")
            return
        self.cmd, self.received, self.last_ns = xyz, time.monotonic(), self.ns

    def reset(self, request, response):
        if self.enabled:
            response.message = "disable before reset"
            return response
        self.stop()
        self.epoch += 1
        self.fault, self.beat = None, 0.
        state = self.exchange()
        response.success = state["epoch"] == self.epoch and not self.fault
        response.message = json.dumps(state)
        return response

    def enable(self, request, response):
        if not request.data:
            self.stop()
        elif self.fault or not self.epoch or time.monotonic()-self.beat > 0.5:
            response.message = self.fault or "missing reset or trial lease"
            return response
        elif not self.enabled:
            self.sub = self.create_subscription(Twist, "/cmd_vel", self.command, 1)
            self.enabled = True
        response.success = True
        return response

    def exchange(self):
        now = time.monotonic()
        ttl = self.cfg.profile.command_ttl_s
        if self.enabled and now-self.beat > 0.5:
            self.stop("trial lease expired")
        if self.enabled and any(self.cmd) and (
                now-self.received > ttl or self.ns-self.last_ns > ttl*1e9):
            self.stop("cmd_vel expired")
        request = dict(seq=self.seq, model=self.model, epoch=self.epoch,
                       enabled=self.enabled, cmd=self.cmd)
        self.conn.sendall((json.dumps(request)+"\n").encode())
        state = json.loads(self.stream.readline(65536))
        if (state["seq"] != self.seq+1 or state["epoch"] != self.epoch
                or state["ns"] <= self.ns):
            raise RuntimeError("Invalid simulation frame, epoch or clock")
        self.seq, self.ns = state["seq"], state["ns"]
        if state["collision"] and not self.fault:
            self.stop("collision")
        state.update(fault=self.fault, model=self.model)
        stamp = Time(nanoseconds=self.ns).to_msg()
        self.clock.publish(Clock(clock=stamp))
        self.gt.publish(String(data=json.dumps(state)))
        v = self.cfg.vehicle
        t = transform("odom", "base_link", stamp, *state["pose"],
                      z=v.envelope.height_m/2-v.center_z_m)
        self.tf.sendTransform(t)
        od = Odometry()
        od.header, od.child_frame_id = t.header, t.child_frame_id
        od.pose.pose.position.x, od.pose.pose.position.y = state["pose"][:2]
        od.pose.pose.position.z = t.transform.translation.z
        od.pose.pose.orientation = t.transform.rotation
        vel = od.twist.twist
        vel.linear.x, vel.linear.y, vel.angular.z = state["velocity"]
        self.odom.publish(od)
        if "scan" in state:
            laser = LaserScan()
            laser.header.stamp, laser.header.frame_id = stamp, "laser"
            laser.angle_min, laser.angle_increment = -math.pi, math.tau/720
            laser.angle_max = laser.angle_min+719*laser.angle_increment
            laser.range_min, laser.range_max = 0.02, 12.
            laser.scan_time = self.cfg.profile.dt_s*6
            laser.ranges = [r if r < 12. else math.inf for r in state.pop("scan")]
            self.laser.publish(laser)
        return state


def main():
    rclpy.init()
    root, model = Path(sys.argv[1]), sys.argv[2]
    sys.path.insert(0, str(root))
    with socket.create_connection(("127.0.0.1", 47651), timeout=5.) as conn:
        node = Bridge(root, model, conn)
        try:
            while rclpy.ok():
                for _ in range(8):
                    rclpy.spin_once(node, timeout_sec=0.)
                node.exchange()
        finally:
            node.stop()
            node.destroy_node()
            rclpy.try_shutdown()


if __name__ == "__main__":
    main()
