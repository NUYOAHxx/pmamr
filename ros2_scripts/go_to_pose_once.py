#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
一次性下发单点导航目标（容器内跑）。GT 模式下 map=odom=真值系。
用法: python3 go_to_pose_once.py X Y YAW_RAD [超时秒=300] [--no-wait]
退出码:
  0 = 导航成功 (SUCCEEDED)
  1 = 导航失败或被取消 (FAILED / CANCELED)
  2 = 导航超时并已主动取消任务 (TIMEOUT)
"""

import argparse
import math
import sys
import time
import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult


def parse_args():
    parser = argparse.ArgumentParser(description="一次性下发 Nav2 单点导航目标")
    parser.add_argument("x", type=float, help="目标点 X 坐标 (m)")
    parser.add_argument("y", type=float, help="目标点 Y 坐标 (m)")
    parser.add_argument("yaw", type=float, help="目标朝向 YAW (rad)")
    parser.add_argument(
        "timeout",
        nargs="?",
        type=float,
        default=300.0,
        help="导航超时时间，单位秒（默认 300.0）",
    )
    parser.add_argument(
        "--no-wait",
        action="store_true",
        help="跳过等待 bt_navigator 激活（适用于已知 Nav2 正在运行时的快速测试）",
    )
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    rclpy.init()
    nav = BasicNavigator()

    try:
        # 1. 优化：自动检测并同步 /clock，确保仿真时间可用
        if not args.no_wait:
            print("等待 Nav2 (bt_navigator) 激活…", flush=True)
            # GT 模式下没有 AMCL，localizer 必须指定为 bt_navigator，否则会死等 amcl/get_state
            nav.waitUntilNav2Active(localizer="bt_navigator")

        goal = PoseStamped()
        goal.header.frame_id = "map"
        goal.header.stamp = nav.get_clock().now().to_msg()
        goal.pose.position.x = args.x
        goal.pose.position.y = args.y
        goal.pose.position.z = 0.0
        goal.pose.orientation.z = math.sin(args.yaw / 2.0)
        goal.pose.orientation.w = math.cos(args.yaw / 2.0)

        print(
            f"下发目标 ({args.x:.2f}, {args.y:.2f}, yaw={math.degrees(args.yaw):.0f}°)，"
            f"超时上限 {args.timeout:.0f}s，等待结果…",
            flush=True,
        )

        # 2. 优化：检查 goToPose 是否成功被服务端接收
        if not nav.goToPose(goal):
            print("[ERROR] 导航目标被拒绝 (Action Server 未就绪或参数非法)", flush=True)
            return 1

        start_sim_ns = nav.get_clock().now().nanoseconds
        start_wall = time.monotonic()

        while not nav.isTaskComplete():
            # 优先按仿真时间计算耗时；若仿真暂停或未启用 sim_time，则用墙钟兜底防死锁
            sim_elapsed = (nav.get_clock().now().nanoseconds - start_sim_ns) / 1e9
            wall_elapsed = time.monotonic() - start_wall
            elapsed = sim_elapsed if sim_elapsed > 0 else wall_elapsed

            if elapsed > args.timeout:
                print(
                    f"[TIMEOUT] 导航超过 {args.timeout:.1f}s（sim={sim_elapsed:.1f}s, wall={wall_elapsed:.1f}s），正在取消任务…",
                    flush=True,
                )
                nav.cancelTask()
                # 3. 优化：给 Action Server 一点时间处理取消请求，避免立刻销毁节点导致取消信号丢失
                time.sleep(0.5)
                return 2

            time.sleep(0.1)

        res = nav.getResult()
        if res == TaskResult.SUCCEEDED:
            print("结果: SUCCEEDED (成功到达)", flush=True)
            return 0
        elif res == TaskResult.CANCELED:
            print("结果: CANCELED (任务被取消)", flush=True)
            return 1
        elif res == TaskResult.FAILED:
            print("结果: FAILED (导航失败)", flush=True)
            return 1
        else:
            print(f"结果: UNKNOWN ({res})", flush=True)
            return 1

    except KeyboardInterrupt:
        print("\n收到中断信号，正在取消当前导航任务…", flush=True)
        nav.cancelTask()
        time.sleep(0.5)
        return 130
    finally:
        nav.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
