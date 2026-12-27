#!/usr/bin/env python3
"""Automated 3D Warehouse SLAM Mapping Tour Driver.

Drives robot_1 around the entire 3D warehouse loop so slam_toolbox builds a
complete, accurate occupancy grid map from Isaac Sim RTX 2D LiDAR scans,
then automatically saves the map to maps/warehouse_realistic.{pgm,yaml}.
"""

from __future__ import annotations

import argparse
import math
import sys
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from slam_toolbox.srv import SaveMap
from std_msgs.msg import String

PROJECT_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PROJECT_ROOT / "fms"))

from robot_controller import compute_go_to_goal
from warehouse_graph import WarehouseGraph


def quat_to_yaw(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class AutoMapper(Node):
    def __init__(self, graph: WarehouseGraph, out_prefix: Path) -> None:
        super().__init__("warehouse_auto_mapper")
        self.graph = graph
        self.out_prefix = out_prefix
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.pose_ok = False
        self.map_ok = False
        self.latest_map: OccupancyGrid | None = None
        self.done = False

        # Complete warehouse tour covering outer loop, center aisle, pickup & dropoff bays
        tour_nodes = [
            "W_MID", "P1", "W_TOP", "M_TOP", "E_TOP", "D1",
            "E_MID", "M_MID", "W_MID", "P2", "W_BOT", "M_BOT",
            "E_BOT", "D2", "E_MID", "M_MID", "W_MID",
        ]
        self.waypoints = [(nid, graph.nodes[nid].x, graph.nodes[nid].y) for nid in tour_nodes if nid in graph.nodes]
        self.wp_idx = 0

        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.create_subscription(PoseStamped, "/robot_1/gt_pose", self._pose_cb, 10)
        map_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(OccupancyGrid, "/map", self._map_cb, map_qos)
        self.save_cli = self.create_client(SaveMap, "/slam_toolbox/save_map")
        self.create_timer(1.0 / 15.0, self._tick)
        self.get_logger().info(f"AutoMapper ready ({len(self.waypoints)} waypoints -> {out_prefix})")

    def _pose_cb(self, msg: PoseStamped) -> None:
        self.x = float(msg.pose.position.x)
        self.y = float(msg.pose.position.y)
        self.yaw = quat_to_yaw(msg.pose.orientation)
        self.pose_ok = True

    def _map_cb(self, msg: OccupancyGrid) -> None:
        self.latest_map = msg
        if not self.map_ok:
            self.map_ok = True
            self.get_logger().info(
                f"SLAM /map active: {msg.info.width}x{msg.info.height} @ {msg.info.resolution:.2f}m/cell "
                f"origin=({msg.info.origin.position.x:.2f}, {msg.info.origin.position.y:.2f})"
            )

    def _publish(self, vx: float, wz: float) -> None:
        t = Twist()
        t.linear.x = float(vx)
        t.angular.z = float(wz)
        self.cmd_pub.publish(t)

    def _tick(self) -> None:
        if self.done or not self.pose_ok or not self.map_ok:
            return
        if self.wp_idx >= len(self.waypoints):
            self._publish(0.0, 0.0)
            self.done = True
            self.get_logger().info("Warehouse mapping tour complete! Saving map via /slam_toolbox/save_map...")
            return

        nid, tx, ty = self.waypoints[self.wp_idx]
        vx, wz, reached = compute_go_to_goal(self.x, self.y, self.yaw, tx, ty, max_linear=0.55)
        if reached:
            self.get_logger().info(f"Reached waypoint {self.wp_idx + 1}/{len(self.waypoints)}: {nid}")
            self.wp_idx += 1
            self._publish(0.0, 0.0)
        else:
            self._publish(vx, wz)


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", default=str(PROJECT_ROOT / "config" / "warehouse_realistic.yaml"))
    parser.add_argument("--out", default=str(PROJECT_ROOT / "maps" / "warehouse_realistic"))
    args = parser.parse_args()

    out_prefix = Path(args.out)
    out_prefix.parent.mkdir(parents=True, exist_ok=True)
    graph = WarehouseGraph(args.config)

    rclpy.init()
    node = AutoMapper(graph, out_prefix)
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)

        if node.done:
            # Give slam_toolbox 1.5s to finish final loop-closure optimization & publish final /map
            t_end = time.monotonic() + 1.5
            while time.monotonic() < t_end:
                rclpy.spin_once(node, timeout_sec=0.1)

            if node.latest_map is None:
                print("[auto_map] ERROR: No /map received!", file=sys.stderr)
                sys.exit(1)

            m = node.latest_map
            w, h = int(m.info.width), int(m.info.height)
            res = float(m.info.resolution)
            ox = float(m.info.origin.position.x)
            oy = float(m.info.origin.position.y)
            # ROS 2 nav2_map_server PGM convention: row 0 at top (flip Y), 0=occ, 254=free, 205=unknown
            buf = bytearray(w * h)
            data = m.data
            for row in range(h):
                src_row = h - 1 - row
                base_src = src_row * w
                base_dst = row * w
                for col in range(w):
                    v = data[base_src + col]
                    if v < 0:
                        buf[base_dst + col] = 205
                    elif v >= 65:
                        buf[base_dst + col] = 0
                    elif v <= 25:
                        buf[base_dst + col] = 254
                    else:
                        buf[base_dst + col] = int(round((100 - v) * 2.54))

            pgm_path = out_prefix.with_suffix(".pgm")
            yaml_path = out_prefix.with_suffix(".yaml")
            with open(pgm_path, "wb") as f:
                f.write(f"P5\n{w} {h}\n255\n".encode("ascii"))
                f.write(buf)
            yaml_path.write_text(
                f"image: {pgm_path.name}\n"
                f"mode: trinary\n"
                f"resolution: {res:.6f}\n"
                f"origin: [{ox:.6f}, {oy:.6f}, 0.0]\n"
                f"negate: 0\n"
                f"occupied_thresh: 0.65\n"
                f"free_thresh: 0.25\n",
                encoding="utf-8",
            )
            print(f"[auto_map] Saved SLAM map ({w}x{h} @ {res:.2f}m, origin=({ox:.2f},{oy:.2f})) -> {pgm_path} & {yaml_path}")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
