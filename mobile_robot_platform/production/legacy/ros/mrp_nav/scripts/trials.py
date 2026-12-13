#!/usr/bin/env python3
"""Independent warehouse trials. All blocking operations have wall-time bounds."""
import argparse
import json
import math
import sys
import time
import uuid
from pathlib import Path

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from action_msgs.msg import GoalStatus
from action_msgs.srv import CancelGoal
from lifecycle_msgs.srv import GetState
from lifecycle_msgs.msg import State
from nav2_msgs.action import NavigateToPose
from nav2_msgs.srv import ClearEntireCostmap
from nav_msgs.msg import Odometry, OccupancyGrid
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String, UInt64
from std_srvs.srv import Trigger, SetBool
from tf2_ros import Buffer, TransformListener, TransformException


def error(target, actual):
    delta = target.inverse().compose(actual)
    return math.hypot(delta.x_m, delta.y_m), abs(delta.yaw_rad)


class Trials(Node):
    def __init__(self, cfg, model):
        super().__init__("warehouse_trials", parameter_overrides=[
            rclpy.parameter.Parameter("use_sim_time", value=True)])
        self.cfg, self.p, self.model = cfg, cfg.profile, model
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.action = ActionClient(self, NavigateToPose, "/navigate_to_pose")
        self.epoch = self.scan = self.odom = self.clear_ns = 0
        self.frame = self.still = self.last = self.log = None
        self.map_ok = False
        self.lease = self.create_publisher(UInt64, "/warehouse/lease", 1)
        self.create_subscription(String, "/gt_raw", self.sample, 200)
        self.create_subscription(Odometry, "/odom", self.on_odom, qos_profile_sensor_data)
        self.create_subscription(LaserScan, "/scan", self.on_scan, qos_profile_sensor_data)
        self.create_subscription(OccupancyGrid, "/map", self.on_map,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.service_clients = {}

    def on_map(self, msg):
        scene = self.cfg.scene
        self.map_ok = (msg.header.frame_id == "map" and msg.info.width == scene.width
                       and msg.info.height == scene.height
                       and abs(msg.info.resolution-scene.resolution_m) < 1e-6)

    def on_odom(self, msg):
        if msg.header.frame_id == "odom" and msg.child_frame_id == "base_link":
            self.odom = Time.from_msg(msg.header.stamp).nanoseconds

    def on_scan(self, msg):
        if msg.header.frame_id == "laser" and len(msg.ranges) and any(map(math.isfinite, msg.ranges)):
            self.scan = Time.from_msg(msg.header.stamp).nanoseconds

    def sample(self, msg):
        from core.models import Pose2D
        f = json.loads(msg.data)
        if f["model"] != self.model:
            raise RuntimeError("Simulator model mismatch")
        if not self.epoch or f["epoch"] < self.epoch:
            return
        if f["epoch"] != self.epoch:
            raise RuntimeError("Unexpected reset")
        if not self.frame and f["seq"] < self.reset_seq:
            return
        if not self.frame and f["seq"] > self.reset_seq+1:
            raise RuntimeError("Missing first GT after reset")
        if self.log:
            self.log.write(msg.data+"\n")
        now = f["ns"]
        center = Pose2D(*f["pose"]).compose(self.cfg.vehicle.base_T_center)
        if self.frame:
            elapsed = (now-self.frame["ns"])*1e-9
            if f["seq"] != self.frame["seq"]+1 or abs(elapsed-self.p.dt_s) > 1e-6:
                raise RuntimeError("GT gap or clock discontinuity")
            distance, turn = error(self.center, center)
            if (not f["enabled"] and not any(f["cmd"])
                    and distance <= self.p.settle_mps*elapsed
                    and turn <= self.p.settle_radps*elapsed):
                if self.still is None:
                    self.still = now
            else:
                self.still = None
        self.frame, self.center, self.last = f, center, time.monotonic()

    def spin(self):
        if self.epoch:
            self.lease.publish(UInt64(data=self.epoch))
        rclpy.spin_once(self, timeout_sec=0.03)

    def wait(self, condition, label, deadline):
        while not condition():
            if time.monotonic() >= deadline:
                raise TimeoutError(label)
            self.spin()

    def call(self, srv, name, deadline, request=None):
        if name not in self.service_clients:
            self.service_clients[name] = self.create_client(srv, name)
        client = self.service_clients[name]
        self.wait(client.service_is_ready, "Missing service "+name, deadline)
        future = client.call_async(request or srv.Request())
        self.wait(future.done, "No response "+name, deadline)
        reply = future.result()
        if hasattr(reply, "success") and not reply.success:
            raise RuntimeError(name+" "+reply.message)
        return reply

    def drive(self, enabled):
        self.call(SetBool, "/warehouse/enable", time.monotonic()+3.,
                  SetBool.Request(data=enabled))

    def startup(self):
        deadline = time.monotonic()+60.
        for name in ("map_server","controller_server","planner_server","behavior_server","bt_navigator"):
            while self.call(GetState, "/"+name+"/get_state", deadline).current_state.id != State.PRIMARY_STATE_ACTIVE:
                self.spin()
                if time.monotonic() >= deadline:
                    raise TimeoutError("Inactive "+name)
        self.wait(self.action.server_is_ready, "Missing NavigateToPose", deadline)
        self.wait(lambda: self.map_ok and self.count_publishers("/cmd_vel") > 0,
                  "Missing map or velocity publisher", deadline)

    def fresh(self):
        if not self.frame or time.monotonic()-self.last > 0.5:
            return False
        ns = self.frame["ns"]
        try:
            latest = self.tf.lookup_transform("map", "laser", Time())
        except TransformException:
            return False
        stamps = (self.scan, self.odom, self.get_clock().now().nanoseconds,
                  Time.from_msg(latest.header.stamp).nanoseconds)
        return (self.map_ok and min(stamps) > self.clear_ns
                and max(abs(ns-t) for t in stamps) < 300000000)

    def settled(self):
        return self.still is not None and self.frame["ns"]-self.still >= self.p.settle_s*1e9

    def reset(self, report):
        from core.models import Pose2D
        self.drive(False)
        self.epoch, self.frame, self.still = 0, None, None
        deadline = time.monotonic()+self.p.reset_timeout_s
        ack = json.loads(self.call(Trigger, "/warehouse/reset", deadline).message)
        report["reset"] = ack
        self.epoch = ack["epoch"]
        self.reset_seq = ack["seq"]
        start = self.cfg.mission.start

        def check(actual):
            d, a = error(start.base_pose, actual)
            if d > self.p.reset_tolerance_m or a > self.p.reset_yaw_rad:
                raise RuntimeError("Start pose outside reset tolerance")
        check(Pose2D(*ack["pose"]))
        if max(map(abs, ack["velocity"])) > 1e-8 or ack["collision"] or ack["enabled"]:
            raise RuntimeError("Reset not stationary or obstructed")
        for scope in ("global","local"):
            self.call(ClearEntireCostmap, f"/{scope}_costmap/clear_entirely_{scope}_costmap", deadline)
        self.clear_ns = max(ack["ns"], self.get_clock().now().nanoseconds)
        self.wait(lambda: self.fresh() and self.settled(), "Reset GT/TF/clock/odom/scan", deadline)
        check(Pose2D(*self.frame["pose"]))
        if self.frame["fault"]:
            raise RuntimeError(self.frame["fault"])

    def trial(self, goal, report):
        self.reset(report)
        pose = goal.base_pose
        request = NavigateToPose.Goal()
        target = request.pose
        target.header.frame_id, target.header.stamp = "map", self.get_clock().now().to_msg()
        target.pose.position.x, target.pose.position.y = pose.x_m, pose.y_m
        target.pose.orientation.z = math.sin(pose.yaw_rad/2)
        target.pose.orientation.w = math.cos(pose.yaw_rad/2)
        self.drive(True)
        self.still = None
        end = self.frame["ns"] + self.p.goal_timeout_s*1e9
        deadline = time.monotonic()+self.p.goal_timeout_s
        pending = self.action.send_goal_async(request)
        result = None
        terminal = False
        try:
            self.wait(pending.done, "Action acceptance timeout", min(deadline,time.monotonic()+5.))
            handle = pending.result()
            report["goal_uuid"] = bytes(handle.goal_id.uuid).hex()
            if not handle.accepted:
                terminal = True
                report["failure"] = "rejected"
            else:
                result = handle.get_result_async()
                while not result.done():
                    if self.frame["collision"]:
                        report["collision"] = self.frame["collision"]
                        break
                    if self.frame["fault"] or not self.fresh():
                        raise RuntimeError(self.frame["fault"] or "Stale feedback")
                    if self.frame["ns"] >= end or time.monotonic() >= deadline:
                        report["failure"] = "timeout"
                        break
                    self.spin()
                terminal = result.done()
        finally:
            try:
                self.drive(False)
            finally:
                if not terminal:
                    cancel_request = CancelGoal.Request()
                    if result is not None:
                        cancel_request.goal_info.goal_id = handle.goal_id
                    cancel = self.call(CancelGoal, "/navigate_to_pose/_action/cancel_goal",
                                       time.monotonic()+4., cancel_request)
                    report["cancel_code"] = cancel.return_code
                    if result is not None:
                        self.wait(result.done, "Cancellation unconfirmed", time.monotonic()+5.)
        if result is not None:
            report["status"] = result.result().status
            report["nav2_success"] = report["status"] == GoalStatus.STATUS_SUCCEEDED
        self.wait(self.settled, "No stationary GT window", time.monotonic()+self.p.reset_timeout_s)
        if not self.fresh():
            raise RuntimeError("Missing final feedback")
        report["collision"] = self.frame["collision"]
        if self.frame["fault"] and not report["collision"]:
            raise RuntimeError(self.frame["fault"])
        distance, turn = error(goal.center_pose, self.center)
        report.update(error_mm=distance*1000, error_deg=math.degrees(turn),
                      settled_ns=self.frame["ns"], precision_ok=distance <= 0.003 and turn <= math.radians(3),
                      in_time=self.frame["ns"] <= end and time.monotonic() <= deadline)
        report["passed"] = (report["nav2_success"] and report["precision_ok"] and report["in_time"]
                            and not report["collision"] and "failure" not in report)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("root", type=Path)
    parser.add_argument("model", choices=["diff","carter","mecanum","omni4","dual_steer"])
    args = parser.parse_args()
    root = args.root.resolve()
    sys.path.insert(0, str(root))
    from core.config import load_manifest
    cfg = load_manifest(f"config/warehouse_01/{args.model}.json", root=root)
    folder = root / "runs" / "nav2" / (cfg.run_id+"_"+uuid.uuid4().hex)
    folder.mkdir(parents=True)
    print(folder, flush=True)
    rclpy.init()
    node = Trials(cfg, args.model)
    try:
        node.startup()
        for goal in cfg.mission.goals:
            node.epoch, node.frame = 0, None
            record = dict(goal=goal.id, model=args.model, passed=False, nav2_success=False, collision=None)
            with (folder/(goal.id+".jsonl")).open("x") as node.log:
                try:
                    node.trial(goal, record)
                except BaseException as exc:
                    record.update(invalid=str(exc), passed=False)
                    raise
                finally:
                    if node.frame and node.frame["collision"]:
                        record["collision"] = node.frame["collision"]
                    node.log = None
                    (folder/(goal.id+".json")).write_text(json.dumps(record, indent=2)+"\n")
                    print(goal.id, record["passed"], flush=True)
    finally:
        try:
            if rclpy.ok():
                node.drive(False)
        finally:
            node.destroy_node()
            rclpy.try_shutdown()


if __name__ == "__main__":
    main()
