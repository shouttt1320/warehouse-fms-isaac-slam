#!/usr/bin/env python3
"""Lightweight 2D Multi-Robot Kinematic Simulator (ROS 2 Jazzy).

Spawns N differential-drive robots on config/warehouse_graph.yaml so you can
test 3..8 robots, dispatching policies, deadlock scenarios, and Space-Time A*
at high speed with minimal CPU/GPU usage.

Publishes per robot (robot_1 .. robot_N):
  /robot_i/pose   (geometry_msgs/PoseStamped, frame: map)
  /robot_i/odom   (nav_msgs/Odometry, frame: map -> robot_i/base_footprint)
  /tf             (tf2_msgs/TFMessage)

Subscribes per robot:
  /robot_i/cmd_vel (geometry_msgs/Twist)
"""

from __future__ import annotations

import argparse
import math
import sys
import time
from dataclasses import dataclass
from pathlib import Path

import rclpy
from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from tf2_msgs.msg import TFMessage

PROJECT_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PROJECT_ROOT / "fms"))

from warehouse_graph import WarehouseGraph


@dataclass
class SimRobot2D:
    robot_id: str
    x: float
    y: float
    yaw: float = 0.0
    vx: float = 0.0
    wz: float = 0.0
    last_cmd_t: float = 0.0


class FleetSim2DNode(Node):
    def __init__(
        self,
        graph: WarehouseGraph,
        num_robots: int,
        speed_scale: float,
        enable_collision: bool = True,
        robot_radius: float = 0.28,
    ) -> None:
        super().__init__("warehouse_sim2d")
        self.graph = graph
        self.speed_scale = speed_scale
        self.enable_collision = enable_collision
        self.robot_radius = robot_radius
        self.robots: dict[str, SimRobot2D] = {}
        self.pose_pubs: dict[str, object] = {}
        self.odom_pubs: dict[str, object] = {}
        self.tf_pub = self.create_publisher(TFMessage, "/tf", 10)

        for sp in graph.spawns[:num_robots]:
            rid = sp["id"]
            n = graph.nodes[sp["node"]]
            self.robots[rid] = SimRobot2D(robot_id=rid, x=n.x, y=n.y, yaw=0.0)
            self.pose_pubs[rid] = self.create_publisher(PoseStamped, f"/{rid}/pose", 10)
            self.odom_pubs[rid] = self.create_publisher(Odometry, f"/{rid}/odom", 10)
            self.create_subscription(
                Twist,
                f"/{rid}/cmd_vel",
                lambda msg, r=rid: self._cmd_cb(r, msg),
                10,
            )

        self._last_t = time.monotonic()
        self.create_timer(1.0 / 30.0, self._step)
        self.get_logger().info(
            f"2D Fleet Simulator started: robots={len(self.robots)}, speed_scale={speed_scale}x"
        )

    def _cmd_cb(self, robot_id: str, msg: Twist) -> None:
        r = self.robots[robot_id]
        r.vx = max(-1.8, min(1.8, float(msg.linear.x)))
        r.wz = max(-2.5, min(2.5, float(msg.angular.z)))
        r.last_cmd_t = time.monotonic()

    def _step(self) -> None:
        now = time.monotonic()
        dt = min(0.1, (now - self._last_t) * self.speed_scale)
        self._last_t = now
        stamp = self.get_clock().now().to_msg()
        tf_msg = TFMessage()

        for rid, r in self.robots.items():
            if now - r.last_cmd_t > 0.6:
                r.vx, r.wz = 0.0, 0.0

            # Differential-drive unicycle integration
            mid_yaw = r.yaw + 0.5 * r.wz * dt
            nx = max(0.35, min(self.graph.width - 0.35, r.x + r.vx * math.cos(mid_yaw) * dt))
            ny = max(0.35, min(self.graph.height - 0.35, r.y + r.vx * math.sin(mid_yaw) * dt))
            r.yaw = math.atan2(math.sin(r.yaw + r.wz * dt), math.cos(r.yaw + r.wz * dt))

            # Physical robot-robot collision blocking (prevents ghosting in --traffic none!)
            blocked_by_robot = False
            if self.enable_collision:
                min_sep = 2.0 * self.robot_radius
                for other_id, other in self.robots.items():
                    if other_id == rid:
                        continue
                    cur_d = math.hypot(r.x - other.x, r.y - other.y)
                    next_d = math.hypot(nx - other.x, ny - other.y)
                    # Block forward motion if moving closer into collision radius
                    if next_d < min_sep and next_d < cur_d:
                        blocked_by_robot = True
                        break

            if not blocked_by_robot:
                r.x = nx
                r.y = ny

            qz = math.sin(0.5 * r.yaw)
            qw = math.cos(0.5 * r.yaw)

            ps = PoseStamped()
            ps.header.stamp = stamp
            ps.header.frame_id = "map"
            ps.pose.position.x = r.x
            ps.pose.position.y = r.y
            ps.pose.orientation.z = qz
            ps.pose.orientation.w = qw
            self.pose_pubs[rid].publish(ps)

            od = Odometry()
            od.header = ps.header
            od.child_frame_id = f"{rid}/base_footprint"
            od.pose.pose = ps.pose
            od.twist.twist.linear.x = r.vx
            od.twist.twist.angular.z = r.wz
            self.odom_pubs[rid].publish(od)

            t = TransformStamped()
            t.header = ps.header
            t.child_frame_id = f"{rid}/base_footprint"
            t.transform.translation.x = r.x
            t.transform.translation.y = r.y
            t.transform.rotation.z = qz
            t.transform.rotation.w = qw
            tf_msg.transforms.append(t)

        self.tf_pub.publish(tf_msg)


def main() -> None:
    parser = argparse.ArgumentParser(description="Lightweight 2D Multi-Robot Warehouse Simulator")
    parser.add_argument("--config", default=str(PROJECT_ROOT / "config" / "warehouse_graph.yaml"))
    parser.add_argument("--robots", type=int, default=4, help="Number of robots (1..8)")
    parser.add_argument("--speed-scale", type=float, default=1.0, help="Time acceleration factor")
    parser.add_argument("--no-collision", action="store_true", help="Disable physical robot-robot collision blocking")
    args = parser.parse_args()

    graph = WarehouseGraph(args.config)
    rclpy.init()
    node = FleetSim2DNode(
        graph,
        num_robots=args.robots,
        speed_scale=args.speed_scale,
        enable_collision=not args.no_collision,
    )
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
