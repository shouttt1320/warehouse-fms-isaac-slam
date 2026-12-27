#!/usr/bin/env python3
"""Central Warehouse Fleet Management System (FMS) ROS 2 Node + Live Web Dashboard.

Works identically with BOTH:
  - sim/sim2d_node.py      (--sim sim2d, 3..8 robots, fast kinematic sim)
  - sim/isaac_fleet_sim.py (--sim isaac, 3 Waffle Pi robots in Isaac Sim 6.2)

ROS 2 Interface per robot (robot_1 .. robot_N):
  Sub: /robot_i/pose    (geometry_msgs/PoseStamped)
  Pub: /robot_i/cmd_vel (geometry_msgs/Twist)

Built-in Web Dashboard:
  http://localhost:<port> (default 8080)
"""

from __future__ import annotations

import argparse
import json
import math
import random
import sys
import threading
import time
from dataclasses import dataclass, field
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import rclpy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, String

FMS_DIR = Path(__file__).resolve().parent
PROJECT_ROOT = FMS_DIR.parent
sys.path.insert(0, str(FMS_DIR))

from robot_controller import compute_go_to_goal
from task_dispatcher import Order, TaskDispatcher
from traffic_manager import TrafficManager
from vda5050_adapter import VDA5050Builder
from warehouse_graph import WarehouseGraph


def quat_to_yaw(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


@dataclass
class RobotAgent:
    robot_id: str
    current_node: str
    x: float = 0.0
    y: float = 0.0
    yaw: float = 0.0
    pose_received: bool = False
    state: str = "IDLE"          # IDLE | TO_PICKUP | LOADING | TO_DROPOFF | UNLOADING | TO_CHARGER | CHARGING | FAULT
    battery: float = 100.0       # 0..100 %
    order_id: str | None = None
    goal_node: str | None = None
    path: list[str] = field(default_factory=list)
    active_edge_target: str | None = None
    dwell_until: float = 0.0
    wait_started: float | None = None
    total_wait_sec: float = 0.0
    total_busy_sec: float = 0.0
    deadhead_m: float = 0.0
    completed_tasks: int = 0
    fault: bool = False
    # Sensor-based localization (AMCL + noisy wheel odom) & GT error telemetry
    gt_x: float = 0.0
    gt_y: float = 0.0
    gt_received: bool = False
    odom_x: float = 0.0
    odom_y: float = 0.0
    odom_yaw: float = 0.0
    odom_received: bool = False
    map_to_odom_dx: float = 0.0
    map_to_odom_dy: float = 0.0
    map_to_odom_dyaw: float = 0.0
    amcl_updates: int = 0
    loc_err_cm: float | None = None


class WarehouseFMSNode(Node):
    def __init__(
        self,
        graph: WarehouseGraph,
        num_robots: int,
        dispatch_policy: str,
        traffic_policy: str,
        max_linear: float,
        auto_orders: bool,
        benchmark_mode: bool,
        scenario: str,
        proactive_charge: bool,
        benchmark_out: Path | None,
        benchmark_timeout: float,
        http_port: int,
        localization: str = "gt",
    ) -> None:
        super().__init__("warehouse_fms_server")
        self.graph = graph
        self.localization = localization
        self.dispatcher = TaskDispatcher(graph, policy=dispatch_policy)
        self.traffic = TrafficManager(graph, policy=traffic_policy)
        self.max_linear = max_linear
        self.auto_orders = auto_orders
        self.benchmark_mode = benchmark_mode
        self.scenario = scenario
        self.proactive_charge = proactive_charge
        self.benchmark_out = benchmark_out
        self.benchmark_timeout = benchmark_timeout

        self._lock = threading.Lock()
        self.start_wall = time.monotonic()
        self.sim_elapsed = 0.0
        self.finished = False

        # Initialize robot agents from graph spawns
        self.robots: dict[str, RobotAgent] = {}
        self.cmd_pubs: dict[str, object] = {}
        self.carry_pubs: dict[str, object] = {}
        self.vda_order_pubs: dict[str, object] = {}
        self.vda_state_pubs: dict[str, object] = {}
        self.viz_pub = self.create_publisher(String, "/warehouse/fleet_viz", 10)
        self.vda = VDA5050Builder(map_id="warehouse_oneway" if graph.is_directed else "warehouse_twoway")
        self.vda_last_orders: dict[str, dict] = {}
        self.vda_last_states: dict[str, dict] = {}
        self.dynamic_obstacle: tuple[float, float] | None = None
        self.create_subscription(PoseStamped, "/warehouse/dynamic_obstacle", self._dyn_obs_cb, 10)

        spawns = graph.spawns[:num_robots]
        for idx, sp in enumerate(spawns):
            rid = sp["id"]
            start_node = sp["node"]
            n = graph.nodes[start_node]
            # Stagger initial battery slightly so cost_based policy has meaningful variety
            init_batt = max(35.0, 100.0 - idx * 14.0)
            agent = RobotAgent(
                robot_id=rid,
                current_node=start_node,
                x=n.x,
                y=n.y,
                battery=init_batt,
            )
            self.robots[rid] = agent
            self.traffic.occupy_node(rid, start_node)

            if self.localization == "amcl":
                amcl_qos = QoSProfile(
                    depth=10,
                    reliability=ReliabilityPolicy.RELIABLE,
                    durability=DurabilityPolicy.TRANSIENT_LOCAL,
                )
                self.create_subscription(
                    PoseWithCovarianceStamped,
                    f"/{rid}/amcl_pose",
                    lambda msg, r=rid: self._amcl_cb(r, msg),
                    amcl_qos,
                )
                self.create_subscription(
                    Odometry,
                    f"/{rid}/odom",
                    lambda msg, r=rid: self._odom_cb(r, msg),
                    10,
                )
                self.create_subscription(
                    PoseStamped,
                    f"/{rid}/gt_pose",
                    lambda msg, r=rid: self._gt_cb(r, msg),
                    10,
                )
            else:
                self.create_subscription(
                    PoseStamped,
                    f"/{rid}/pose",
                    lambda msg, r=rid: self._pose_cb(r, msg),
                    10,
                )
            self.cmd_pubs[rid] = self.create_publisher(Twist, f"/{rid}/cmd_vel", 10)
            self.carry_pubs[rid] = self.create_publisher(Bool, f"/{rid}/carrying", 10)
            self.vda_order_pubs[rid] = self.create_publisher(String, f"/vda5050/{rid}/order", 10)
            self.vda_state_pubs[rid] = self.create_publisher(String, f"/vda5050/{rid}/state", 10)

        # Orders & KPI counters
        self.orders: list[Order] = []
        self._order_seq = 1
        self._next_auto_order_t = 2.0
        if benchmark_mode:
            src_orders = graph.burst20_orders if (scenario == "burst20" and graph.burst20_orders) else graph.benchmark_orders
            self._bench_queue = list(src_orders)
        else:
            self._bench_queue = []
        self.deadlock_events = 0
        self.wfg_cycles_resolved = 0
        self.proximity_warnings = 0
        self._prox_cooldown: dict[tuple[str, str], float] = {}
        self.event_log: list[str] = []

        self._log(
            f"FMS started: robots={num_robots}, dispatch={dispatch_policy}, "
            f"traffic={traffic_policy}, benchmark={benchmark_mode}"
        )

        # Control loop at 15 Hz
        self._last_tick = time.monotonic()
        self.create_timer(1.0 / 15.0, self._control_tick)

        # Optional embedded HTTP dashboard server
        self.httpd: ThreadingHTTPServer | None = None
        if http_port > 0:
            self._start_http_server(http_port)

    def _log(self, text: str) -> None:
        stamp = f"{self.sim_elapsed:6.1f}s"
        line = f"[{stamp}] {text}"
        self.event_log.append(line)
        if len(self.event_log) > 40:
            self.event_log = self.event_log[-40:]
        self.get_logger().info(text)

    def _pose_cb(self, robot_id: str, msg: PoseStamped) -> None:
        with self._lock:
            r = self.robots[robot_id]
            r.x = float(msg.pose.position.x)
            r.y = float(msg.pose.position.y)
            r.yaw = quat_to_yaw(msg.pose.orientation)
            r.pose_received = True

    def _amcl_cb(self, robot_id: str, msg: PoseWithCovarianceStamped) -> None:
        with self._lock:
            r = self.robots[robot_id]
            ax = float(msg.pose.pose.position.x)
            ay = float(msg.pose.pose.position.y)
            ayaw = quat_to_yaw(msg.pose.pose.orientation)
            r.x, r.y, r.yaw = ax, ay, ayaw
            r.pose_received = True
            r.amcl_updates += 1
            if r.odom_received:
                dyaw = math.atan2(math.sin(ayaw - r.odom_yaw), math.cos(ayaw - r.odom_yaw))
                c, s = math.cos(dyaw), math.sin(dyaw)
                r.map_to_odom_dyaw = dyaw
                r.map_to_odom_dx = ax - (r.odom_x * c - r.odom_y * s)
                r.map_to_odom_dy = ay - (r.odom_x * s + r.odom_y * c)
            if r.gt_received:
                r.loc_err_cm = round(math.hypot(r.x - r.gt_x, r.y - r.gt_y) * 100.0, 1)

    def _odom_cb(self, robot_id: str, msg: Odometry) -> None:
        with self._lock:
            r = self.robots[robot_id]
            ox = float(msg.pose.pose.position.x)
            oy = float(msg.pose.pose.position.y)
            oyaw = quat_to_yaw(msg.pose.pose.orientation)
            r.odom_x, r.odom_y, r.odom_yaw = ox, oy, oyaw
            r.odom_received = True
            if r.amcl_updates > 0:
                c, s = math.cos(r.map_to_odom_dyaw), math.sin(r.map_to_odom_dyaw)
                r.x = r.map_to_odom_dx + (ox * c - oy * s)
                r.y = r.map_to_odom_dy + (ox * s + oy * c)
                r.yaw = math.atan2(math.sin(oyaw + r.map_to_odom_dyaw), math.cos(oyaw + r.map_to_odom_dyaw))
                r.pose_received = True
                if r.gt_received:
                    r.loc_err_cm = round(math.hypot(r.x - r.gt_x, r.y - r.gt_y) * 100.0, 1)

    def _gt_cb(self, robot_id: str, msg: PoseStamped) -> None:
        """Strictly for GT vs AMCL localization accuracy telemetry (never used for control in AMCL mode)."""
        with self._lock:
            r = self.robots[robot_id]
            r.gt_x = float(msg.pose.position.x)
            r.gt_y = float(msg.pose.position.y)
            r.gt_received = True
            if r.pose_received:
                r.loc_err_cm = round(math.hypot(r.x - r.gt_x, r.y - r.gt_y) * 100.0, 1)

    def _dyn_obs_cb(self, msg: PoseStamped) -> None:
        with self._lock:
            self.dynamic_obstacle = (float(msg.pose.position.x), float(msg.pose.position.y))

    def _emit_vda_order(self, r: RobotAgent, final_action: str | None = None) -> None:
        seq = [r.current_node] + [n for n in r.path if n != r.current_node]
        if not seq:
            return
        # Base (released) = current + next granted node; Horizon = remaining planned path
        released = min(len(seq), 2)
        payload = self.vda.build_order(
            robot_id=r.robot_id,
            order_id=r.order_id or f"SYS_{r.state}",
            order_update_id=0,
            node_sequence=seq,
            released_count=released,
            graph_nodes=self.graph.nodes,
            final_action=final_action,
        )
        self.vda_last_orders[r.robot_id] = payload
        msg = String()
        msg.data = json.dumps(payload)
        self.vda_order_pubs[r.robot_id].publish(msg)

    def add_order(
        self,
        pickup: str | None = None,
        dropoff: str | None = None,
        order_id: str | None = None,
        priority: str = "normal",
    ) -> Order:
        pickups = self.graph.nodes_by_type("pickup")
        dropoffs = self.graph.nodes_by_type("dropoff")
        if pickup is None or dropoff is None:
            # Always Inbound (P1/P2) -> Outbound (D1/D2) so pickup/dropoff visuals match warehouse zones!
            pickup = pickup or random.choice(pickups)
            dropoff = dropoff or random.choice(dropoffs)
        oid = order_id or f"ORD-{self._order_seq:02d}"
        self._order_seq += 1
        order = Order(
            order_id=oid,
            pickup=pickup,
            dropoff=dropoff,
            created_time=self.sim_elapsed,
            priority=priority,
        )
        self.orders.append(order)
        tag = " [URGENT]" if priority == "urgent" else ""
        self._log(f"New order {oid}{tag}: {pickup} -> {dropoff}")
        return order

    def toggle_fault(self, robot_id: str) -> bool:
        with self._lock:
            if robot_id not in self.robots:
                return False
            r = self.robots[robot_id]
            r.fault = not r.fault
            if r.fault:
                r.state = "FAULT"
                r.path.clear()
                r.active_edge_target = None
                self.traffic.clear_robot(robot_id)
                self.traffic.occupy_node(robot_id, r.current_node)
                # Re-queue active order if robot had not picked up yet
                if r.order_id:
                    for o in self.orders:
                        if o.order_id == r.order_id and o.status != "DONE":
                            o.status = "PENDING"
                            o.assigned_robot = None
                            self._log(f"{robot_id} FAULT -> Re-queued {o.order_id}")
                            break
                    r.order_id = None
                self._log(f"{robot_id} FAULT injected at {r.current_node} (node blocked)")
            else:
                r.state = "IDLE"
                self._log(f"{robot_id} recovered -> IDLE")
            return r.fault

    def _blocked_nodes(self) -> set[str]:
        nodes = {r.current_node for r in self.robots.values() if r.fault}
        # Dynamic Safety Zone: temporarily block graph nodes near the patrolling worker
        if self.dynamic_obstacle is not None:
            ox, oy = self.dynamic_obstacle
            for nid, gn in self.graph.nodes.items():
                if math.hypot(gn.x - ox, gn.y - oy) < 1.55:
                    nodes.add(nid)
        return nodes

    def _apply_cbs_joint_paths(self, exclude_robot: str) -> None:
        """Apply coordinated detours from CBS to all other moving robots."""
        if self.traffic.policy != "cbs" or not self.traffic.last_joint_paths:
            return
        for other_id, jpath in self.traffic.last_joint_paths.items():
            if other_id == exclude_robot or other_id not in self.robots:
                continue
            o = self.robots[other_id]
            if not o.fault and o.goal_node and o.state in ("TO_PICKUP", "TO_DROPOFF", "TO_CHARGER") and jpath:
                o.path = list(jpath)

    def _active_agents_sg(self) -> dict[str, tuple[str, str]]:
        """Return {robot_id: (current_node, goal_node)} for all currently moving robots (for CBS)."""
        out: dict[str, tuple[str, str]] = {}
        for r in self.robots.values():
            if not r.fault and r.goal_node and r.state in ("TO_PICKUP", "TO_DROPOFF", "TO_CHARGER"):
                start = r.active_edge_target or r.current_node
                out[r.robot_id] = (start, r.goal_node)
        return out

    def _find_free_charger(self, exclude_robot: str) -> str | None:
        chargers = self.graph.nodes_by_type("charger")
        occupied: set[str] = set()
        for r in self.robots.values():
            if r.robot_id == exclude_robot:
                continue
            if r.current_node in chargers:
                occupied.add(r.current_node)
            if r.goal_node in chargers:
                occupied.add(r.goal_node)
        for c in chargers:
            if c not in occupied:
                return c
        return None

    def _publish_cmd(self, robot_id: str, vx: float, wz: float) -> None:
        msg = Twist()
        msg.linear.x = float(vx)
        msg.angular.z = float(wz)
        self.cmd_pubs[robot_id].publish(msg)

    def _control_tick(self) -> None:
        now = time.monotonic()
        dt = min(0.2, now - self._last_tick)
        self._last_tick = now

        with self._lock:
            self.sim_elapsed = now - self.start_wall
            self.traffic.prune_old_reservations(self.sim_elapsed)

            # 1. Spawn scheduled benchmark orders or periodic random orders
            if self.benchmark_mode:
                while self._bench_queue and self.sim_elapsed >= float(self._bench_queue[0]["release_sec"]):
                    item = self._bench_queue.pop(0)
                    self.add_order(
                        item["pickup"],
                        item["dropoff"],
                        item["id"],
                        priority=str(item.get("priority", "normal")),
                    )
            elif self.auto_orders and self.sim_elapsed >= self._next_auto_order_t:
                pending_count = sum(1 for o in self.orders if o.status == "PENDING")
                if pending_count < 4:
                    self.add_order()
                self._next_auto_order_t = self.sim_elapsed + 6.5

            blocked = self._blocked_nodes()

            # 2. Battery management for IDLE robots (reactive <22%, or proactive <50% when no pending orders)
            has_pending = any(o.status == "PENDING" for o in self.orders)
            for r in self.robots.values():
                if r.fault:
                    continue
                low_thresh = 50.0 if (self.proactive_charge and not has_pending) else 22.0
                if r.state == "IDLE" and r.battery < low_thresh:
                    charger = self._find_free_charger(r.robot_id)
                    if charger and r.current_node != charger:
                        r.goal_node = charger
                        r.path = self.traffic.plan_path(r.robot_id, r.current_node, charger, self.sim_elapsed, blocked)
                        r.state = "TO_CHARGER"
                        self._log(f"{r.robot_id} charge ({r.battery:.0f}%) -> {charger}")
                    elif charger and r.current_node == charger:
                        r.state = "CHARGING"

            # 3. Dispatch pending orders to IDLE robots (supports batch Hungarian & greedy policies)
            pending_orders = [o for o in self.orders if o.status == "PENDING"]
            idle_candidates = [
                {"id": r.robot_id, "node": r.current_node, "battery": r.battery}
                for r in self.robots.values()
                if r.state == "IDLE" and r.pose_received and not r.fault and r.battery >= 22.0
            ]
            for order, chosen_id in self.dispatcher.assign_batch(pending_orders, idle_candidates, blocked):
                r = self.robots[chosen_id]
                path = self.traffic.plan_path(
                    chosen_id, r.current_node, order.pickup, self.sim_elapsed, blocked, self._active_agents_sg()
                )
                if not path:
                    continue
                order.status = "ASSIGNED"
                order.assigned_robot = chosen_id
                order.assigned_time = self.sim_elapsed
                r.order_id = order.order_id
                r.goal_node = order.pickup
                r.path = path
                r.state = "TO_PICKUP"
                self._apply_cbs_joint_paths(chosen_id)
                self._emit_vda_order(r, final_action="pick")
                self._log(f"Assigned {order.order_id} ({order.pickup}->{order.dropoff}) to {chosen_id}")

            # 3.2 Urgent Order Preemption: if an URGENT order is still PENDING, redirect the closest
            # empty (TO_PICKUP) robot that is currently heading to a normal order!
            still_urgent = [o for o in self.orders if o.status == "PENDING" and o.priority == "urgent"]
            for u_order in still_urgent:
                best_r: RobotAgent | None = None
                best_dist = float("inf")
                for r in self.robots.values():
                    if r.fault or not r.pose_received or r.state != "TO_PICKUP" or r.active_edge_target is not None:
                        continue
                    cur_ord = next((o for o in self.orders if o.order_id == r.order_id), None)
                    if cur_ord is None or cur_ord.priority == "urgent":
                        continue
                    d = self.graph.distance(r.current_node, u_order.pickup)
                    if d < best_dist:
                        best_dist = d
                        best_r = r
                if best_r is not None:
                    new_path = self.traffic.plan_path(
                        best_r.robot_id, best_r.current_node, u_order.pickup, self.sim_elapsed, blocked, self._active_agents_sg()
                    )
                    if new_path:
                        old_ord = next((o for o in self.orders if o.order_id == best_r.order_id), None)
                        old_id = old_ord.order_id if old_ord else "-"
                        if old_ord:
                            old_ord.status = "PENDING"
                            old_ord.assigned_robot = None
                        u_order.status = "ASSIGNED"
                        u_order.assigned_robot = best_r.robot_id
                        u_order.assigned_time = self.sim_elapsed
                        best_r.order_id = u_order.order_id
                        best_r.goal_node = u_order.pickup
                        best_r.path = new_path
                        best_r.wait_started = None
                        self._emit_vda_order(best_r, final_action="pick")
                        self._log(f"⚡ URGENT PREEMPT: {best_r.robot_id} switches {old_id} -> {u_order.order_id} ({u_order.pickup}->{u_order.dropoff})")

            # 3.5 Station clearance: never leave an IDLE robot parked on a pickup/dropoff bay
            for r in self.robots.values():
                if r.fault or r.state != "IDLE" or not r.pose_received:
                    continue
                if self.graph.nodes[r.current_node].node_type in ("pickup", "dropoff"):
                    evac = self.traffic.find_yield_node(r.robot_id, r.current_node, blocked)
                    if evac is None and self.graph.adj.get(r.current_node):
                        evac = self.graph.adj[r.current_node][0][0]
                    if evac and evac not in blocked:
                        r.goal_node = evac
                        r.path = [r.current_node, evac]
                        r.state = "EVACUATING"
                        self._log(f"IDLE CLEARANCE: {r.robot_id} vacates station {r.current_node} -> {evac}")

            # 4. Step each robot state machine & traffic permissions
            for r in self.robots.values():
                if r.fault or not r.pose_received:
                    self._publish_cmd(r.robot_id, 0.0, 0.0)
                    continue

                if r.state == "CHARGING":
                    self._publish_cmd(r.robot_id, 0.0, 0.0)
                    r.battery = min(100.0, r.battery + 18.0 * dt)
                    if r.battery >= 92.0:
                        r.state = "IDLE"
                        self._log(f"{r.robot_id} charged ({r.battery:.0f}%) -> IDLE")
                    continue

                if r.state in ("LOADING", "UNLOADING"):
                    r.total_busy_sec += dt
                    self._publish_cmd(r.robot_id, 0.0, 0.0)
                    if self.sim_elapsed >= r.dwell_until:
                        order = next((o for o in self.orders if o.order_id == r.order_id), None)
                        if r.state == "LOADING" and order:
                            order.status = "PICKED_UP"
                            r.goal_node = order.dropoff
                            r.path = self.traffic.plan_path(
                                r.robot_id, r.current_node, order.dropoff, self.sim_elapsed, blocked, self._active_agents_sg()
                            )
                            self._apply_cbs_joint_paths(r.robot_id)
                            r.state = "TO_DROPOFF"
                            self._emit_vda_order(r, final_action="drop")
                        elif r.state == "UNLOADING":
                            if order:
                                order.status = "DONE"
                                order.completed_time = self.sim_elapsed
                            r.order_id = None
                            r.goal_node = None
                            r.completed_tasks += 1
                            r.state = "IDLE"
                            self._log(f"{r.robot_id} completed {order.order_id if order else 'task'}")
                    continue

                if r.state == "IDLE":
                    self._publish_cmd(r.robot_id, 0.0, 0.0)
                    continue

                # Moving states: TO_PICKUP | TO_DROPOFF | TO_CHARGER | EVACUATING
                if r.state != "EVACUATING":
                    r.total_busy_sec += dt

                # If no active edge target, pop next node from planned path
                if r.active_edge_target is None:
                    while r.path and r.path[0] == r.current_node:
                        r.path.pop(0)

                    if not r.path:
                        # Only trigger station actions if physically AT the goal node!
                        self._publish_cmd(r.robot_id, 0.0, 0.0)
                        if r.goal_node and r.current_node != r.goal_node:
                            # Path temporarily blocked (e.g. worker nearby) -> wait & replan
                            r.path = self.traffic.plan_path(
                                r.robot_id, r.current_node, r.goal_node, self.sim_elapsed, blocked
                            )
                            r.total_wait_sec += dt
                            continue
                        if r.state == "TO_PICKUP":
                            r.state = "LOADING"
                            r.dwell_until = self.sim_elapsed + 1.2
                        elif r.state == "TO_DROPOFF":
                            r.state = "UNLOADING"
                            r.dwell_until = self.sim_elapsed + 1.2
                        elif r.state == "TO_CHARGER":
                            r.state = "CHARGING"
                        elif r.state == "EVACUATING":
                            r.goal_node = None
                            r.state = "IDLE"
                        continue

                    nxt = r.path[0]
                    if nxt in blocked:
                        # Replan around newly faulted robot
                        if r.goal_node:
                            r.path = self.traffic.plan_path(
                                r.robot_id, r.current_node, r.goal_node, self.sim_elapsed, blocked
                            )
                        self._publish_cmd(r.robot_id, 0.0, 0.0)
                        continue

                    if self.traffic.request_step(r.robot_id, r.current_node, nxt):
                        r.active_edge_target = nxt
                        r.wait_started = None
                    else:
                        # Waiting for traffic clearance
                        r.total_wait_sec += dt
                        if r.wait_started is None:
                            r.wait_started = self.sim_elapsed
                        elif (self.sim_elapsed - r.wait_started) > 3.5:
                            # Deadlock / prolonged congestion detected -> reroute dynamically!
                            self.deadlock_events += 1
                            r.wait_started = self.sim_elapsed
                            if r.goal_node:
                                r.path = self.traffic.plan_path(
                                    r.robot_id, r.current_node, r.goal_node, self.sim_elapsed, blocked | {nxt}
                                )
                            self._log(f"Traffic congestion/deadlock resolved for {r.robot_id} at {r.current_node}")
                        self._publish_cmd(r.robot_id, 0.0, 0.0)
                        continue

                # Drive toward active_edge_target (with local dynamic-obstacle safety stop!)
                tgt_node = self.graph.nodes[r.active_edge_target]
                vx, wz, reached = compute_go_to_goal(
                    r.x, r.y, r.yaw, tgt_node.x, tgt_node.y, max_linear=self.max_linear
                )
                if not reached and self.dynamic_obstacle is not None:
                    ox, oy = self.dynamic_obstacle
                    d_obs = math.hypot(ox - r.x, oy - r.y)
                    ang_to_obs = math.atan2(oy - r.y, ox - r.x)
                    rel_ang = abs(math.atan2(math.sin(ang_to_obs - r.yaw), math.cos(ang_to_obs - r.yaw)))
                    # Crosswalk stop-line: if heading into the worker's corridor (x ≈ ox) while worker is nearby,
                    # stop ~1.5m BEFORE entering the corner so the worker passes cleanly without grazing!
                    approaching_worker_lane = (
                        abs(tgt_node.x - ox) < 0.8
                        and abs(tgt_node.y - oy) < 2.8
                        and 1.15 <= abs(r.x - ox) <= 2.2
                    )
                    if approaching_worker_lane or d_obs < 1.45 or (d_obs < 2.0 and rel_ang < math.radians(85.0)):
                        vx, wz = 0.0, 0.0
                        r.total_wait_sec += dt
                if reached:
                    prev_node = r.current_node
                    if r.state == "TO_PICKUP":
                        r.deadhead_m += self.graph.distance(prev_node, r.active_edge_target)
                    r.current_node = r.active_edge_target
                    r.active_edge_target = None
                    if r.path and r.path[0] == r.current_node:
                        r.path.pop(0)
                    self.traffic.release_edge_and_prev(r.robot_id, prev_node, r.current_node)
                    self._publish_cmd(r.robot_id, 0.0, 0.0)
                else:
                    # Drain battery proportionally to movement
                    r.battery = max(5.0, r.battery - (0.35 + 0.45 * abs(vx)) * dt)
                    self._publish_cmd(r.robot_id, vx, wz)

            # 4.5 Instant Wait-For Graph (WFG) DFS Deadlock Cycle Detection & Smart Yield Resolution
            cycles = self.traffic.detect_deadlock_cycles()
            for cyc in cycles:
                # Prefer yielding a robot that actually HAS a free adjacent node (never get stuck trying
                # to make a robot inside a dead-end charger spur like C1/C2/C3 yield!)
                def _yield_score(rid: str) -> tuple[int, str]:
                    rb = self.robots.get(rid)
                    if not rb or rb.fault or rb.active_edge_target is not None:
                        return (-1, rid)
                    yn = self.traffic.find_yield_node(rid, rb.current_node, blocked)
                    return (1 if yn is not None else 0, rid)

                resolved = False
                for victim_id in sorted(cyc, key=_yield_score, reverse=True):
                    v = self.robots.get(victim_id)
                    if not v or v.fault or v.active_edge_target is not None:
                        continue
                    blocked_nxt = v.path[0] if v.path else None
                    avoid = blocked | ({blocked_nxt} if blocked_nxt else set())

                    # 1) Try rerouting around ALL currently locked nodes first
                    locked_others = {n for n, h in self.traffic.node_locks.items() if h != victim_id}
                    new_path = (
                        self.traffic.plan_path(v.robot_id, v.current_node, v.goal_node, self.sim_elapsed, avoid | locked_others)
                        if v.goal_node
                        else []
                    )
                    if new_path and len(new_path) > 1 and new_path[1] != blocked_nxt:
                        v.path = new_path
                        self.traffic.clear_wait(victim_id)
                        v.wait_started = None
                        self.deadlock_events += 1
                        self.wfg_cycles_resolved += 1
                        self._log(f"WFG CYCLE {'->'.join(cyc)} -> rerouted {victim_id}")
                        resolved = True
                        break

                    # 2) Step aside to a free adjacent node so the trapped robot (e.g. exiting C1/C2/C3) can pass!
                    yield_node = self.traffic.find_yield_node(victim_id, v.current_node, avoid)
                    if yield_node:
                        if v.state == "TO_CHARGER" and self.proactive_charge:
                            v.state = "EVACUATING"
                            v.goal_node = yield_node
                            v.path = [v.current_node, yield_node]
                        elif v.goal_node:
                            tail = self.traffic.plan_path(v.robot_id, yield_node, v.goal_node, self.sim_elapsed, blocked)
                            v.path = [v.current_node, yield_node] + (tail[1:] if len(tail) > 1 else [])
                        else:
                            v.path = [v.current_node, yield_node]
                        self.traffic.clear_wait(victim_id)
                        v.wait_started = None
                        self.deadlock_events += 1
                        self.wfg_cycles_resolved += 1
                        self._log(f"WFG CYCLE {'->'.join(cyc)} -> {victim_id} steps aside {v.current_node} -> {yield_node}")
                        resolved = True
                        break
                if not resolved:
                    self.deadlock_events += 1

            # 4.6 Idle Push-Aside: if a moving robot is blocked by an IDLE robot, push the IDLE robot forward
            for waiter_id, blocker_id in list(self.traffic.wait_for.items()):
                b = self.robots.get(blocker_id)
                if not b or b.fault or b.state != "IDLE" or b.active_edge_target is not None:
                    continue
                evac = self.traffic.find_yield_node(blocker_id, b.current_node, blocked)
                if evac is None and self.graph.adj.get(b.current_node):
                    # Even if next node is occupied, step into queue so chain propagates along one-way loop
                    for cand, _ in self.graph.adj[b.current_node]:
                        if cand not in blocked:
                            evac = cand
                            break
                if evac:
                    b.goal_node = evac
                    b.path = [b.current_node, evac]
                    b.state = "EVACUATING"
                    self._log(f"IDLE PUSH: {blocker_id} moves {b.current_node} -> {evac} to unblock {waiter_id}")

            # 5. Pairwise proximity/collision monitor (crucial for comparing traffic=none vs locked!)
            r_list = list(self.robots.values())
            for i in range(len(r_list)):
                for j in range(i + 1, len(r_list)):
                    ra, rb = r_list[i], r_list[j]
                    if not (ra.pose_received and rb.pose_received):
                        continue
                    d = math.hypot(ra.x - rb.x, ra.y - rb.y)
                    if d < 0.65:
                        key = (ra.robot_id, rb.robot_id)
                        last_t = self._prox_cooldown.get(key, -10.0)
                        if self.sim_elapsed - last_t > 2.5:
                            self.proximity_warnings += 1
                            self._prox_cooldown[key] = self.sim_elapsed
                            self._log(f"PROXIMITY WARNING: {ra.robot_id} <-> {rb.robot_id} (d={d:.2f}m)")

            # 5.4 Publish 3D Viewport Visualization (planned paths + semantic state colors + station cargo) at ~5 Hz
            if int(self.sim_elapsed * 15) % 3 == 0:
                robots_viz = {}
                for r in self.robots.values():
                    pts = [[round(r.x, 3), round(r.y, 3)]]
                    if r.active_edge_target and r.active_edge_target in self.graph.nodes:
                        tn = self.graph.nodes[r.active_edge_target]
                        pts.append([round(tn.x, 3), round(tn.y, 3)])
                    for nid in r.path:
                        if nid in self.graph.nodes:
                            gn = self.graph.nodes[nid]
                            pt = [round(gn.x, 3), round(gn.y, 3)]
                            if pt != pts[-1]:
                                pts.append(pt)
                    robots_viz[r.robot_id] = {"state": r.state, "path_xy": pts}
                vmsg = String()
                vmsg.data = json.dumps({"robots": robots_viz, "stations": self._station_cargo_snapshot()})
                self.viz_pub.publish(vmsg)

            # 5.5 Publish VDA 5050 State telemetry & carrying visual state (~2 Hz per robot)
            if int(self.sim_elapsed * 15) % 8 == 0:
                for r in self.robots.values():
                    cmsg = Bool()
                    cmsg.data = r.state in ("TO_DROPOFF", "UNLOADING")
                    self.carry_pubs[r.robot_id].publish(cmsg)
                    st_payload = self.vda.build_state(
                        robot_id=r.robot_id,
                        order_id=r.order_id,
                        last_node_id=r.current_node,
                        state_name=r.state,
                        x=r.x,
                        y=r.y,
                        yaw=r.yaw,
                        battery=r.battery,
                        fault=r.fault,
                    )
                    self.vda_last_states[r.robot_id] = st_payload
                    smsg = String()
                    smsg.data = json.dumps(st_payload)
                    self.vda_state_pubs[r.robot_id].publish(smsg)

            # 6. Benchmark completion check
            if self.benchmark_mode and not self.finished:
                all_released = len(self._bench_queue) == 0
                all_done = all_released and all(o.status == "DONE" for o in self.orders) and len(self.orders) > 0
                timed_out = self.sim_elapsed >= self.benchmark_timeout
                if all_done or timed_out:
                    self.finished = True
                    self._save_benchmark_report(timed_out=timed_out)

    def get_kpi_snapshot(self) -> dict:
        completed = [o for o in self.orders if o.status == "DONE"]
        elapsed_min = max(self.sim_elapsed / 60.0, 1e-4)
        total_wait = sum(r.total_wait_sec for r in self.robots.values())
        avg_util = (
            100.0
            * sum(r.total_busy_sec for r in self.robots.values())
            / max(len(self.robots) * max(self.sim_elapsed, 1e-3), 1e-3)
        )
        avg_cycle = (
            sum((o.completed_time - o.created_time) for o in completed if o.completed_time is not None)
            / len(completed)
            if completed
            else 0.0
        )
        urgent_done = [o for o in completed if o.priority == "urgent" and o.completed_time is not None]
        urgent_cycle = (
            sum((o.completed_time - o.created_time) for o in urgent_done) / len(urgent_done)
            if urgent_done
            else 0.0
        )
        total_deadhead = sum(r.deadhead_m for r in self.robots.values())
        loc_errs = [r.loc_err_cm for r in self.robots.values() if r.loc_err_cm is not None]
        avg_loc_err_cm = round(sum(loc_errs) / len(loc_errs), 1) if loc_errs else None
        return {
            "elapsed_sec": round(self.sim_elapsed, 2),
            "dispatch_policy": self.dispatcher.policy,
            "traffic_policy": self.traffic.policy,
            "localization_mode": self.localization,
            "avg_loc_err_cm": avg_loc_err_cm,
            "num_robots": len(self.robots),
            "orders_total": len(self.orders),
            "orders_completed": len(completed),
            "orders_pending": sum(1 for o in self.orders if o.status == "PENDING"),
            "throughput_per_min": round(len(completed) / elapsed_min, 2),
            "avg_order_cycle_sec": round(avg_cycle, 2),
            "urgent_cycle_sec": round(urgent_cycle, 2),
            "total_deadhead_m": round(total_deadhead, 1),
            "total_wait_sec": round(total_wait, 2),
            "avg_plan_ms": self.traffic.avg_plan_ms(),
            "deadlock_events": self.deadlock_events,
            "wfg_cycles_resolved": self.wfg_cycles_resolved,
            "proximity_warnings": self.proximity_warnings,
            "avg_utilization_pct": round(avg_util, 1),
        }

    def _station_cargo_snapshot(self) -> dict[str, dict]:
        """Compute live waiting cargo at pickup stations and incoming/delivered cargo at dropoff stations."""
        snap: dict[str, dict] = {}
        for nid, node in self.graph.nodes.items():
            if node.node_type in ("pickup", "dropoff"):
                snap[nid] = {
                    "type": node.node_type,
                    "x": round(node.x, 3),
                    "y": round(node.y, 3),
                    "waiting": 0,
                    "urgent": 0,
                    "incoming": 0,
                    "delivered": 0,
                    "waiting_orders": [],
                }
        for o in self.orders:
            if o.status == "PENDING":
                if o.pickup in snap:
                    snap[o.pickup]["waiting"] += 1
                    if o.priority == "urgent":
                        snap[o.pickup]["urgent"] += 1
                    snap[o.pickup]["waiting_orders"].append(
                        {"id": o.order_id, "dropoff": o.dropoff, "priority": o.priority, "robot": None}
                    )
            elif o.status == "ASSIGNED":
                rob = self.robots.get(o.assigned_robot) if o.assigned_robot else None
                carrying = rob is not None and rob.state in ("TO_DROPOFF", "UNLOADING")
                if not carrying and o.pickup in snap:
                    snap[o.pickup]["waiting"] += 1
                    if o.priority == "urgent":
                        snap[o.pickup]["urgent"] += 1
                    snap[o.pickup]["waiting_orders"].append(
                        {"id": o.order_id, "dropoff": o.dropoff, "priority": o.priority, "robot": o.assigned_robot}
                    )
                elif carrying and o.dropoff in snap:
                    snap[o.dropoff]["incoming"] += 1
            elif o.status == "DONE":
                if o.dropoff in snap:
                    snap[o.dropoff]["delivered"] += 1
        for s in snap.values():
            s["waiting_orders"].sort(key=lambda x: (0 if x["priority"] == "urgent" else 1, x["id"]))
        return snap

    def get_full_state(self) -> dict:
        with self._lock:
            return {
                "graph": self.graph.to_dict(),
                "kpi": self.get_kpi_snapshot(),
                "traffic": self.traffic.snapshot(),
                "stations": self._station_cargo_snapshot(),
                "robots": [
                    {
                        "id": r.robot_id,
                        "x": round(r.x, 3),
                        "y": round(r.y, 3),
                        "yaw": round(r.yaw, 3),
                        "node": r.current_node,
                        "state": r.state,
                        "carrying": r.state in ("TO_DROPOFF", "UNLOADING"),
                        "battery": round(r.battery, 1),
                        "order_id": r.order_id,
                        "order_summary": next(
                            (f"{o.pickup} → {o.dropoff}" for o in self.orders if o.order_id == r.order_id),
                            None,
                        ),
                        "order_priority": next(
                            (o.priority for o in self.orders if o.order_id == r.order_id),
                            "normal",
                        ),
                        "goal_node": r.goal_node,
                        "path": list(r.path),
                        "active_edge_target": r.active_edge_target,
                        "completed_tasks": r.completed_tasks,
                        "wait_sec": round(r.total_wait_sec, 1),
                        "deadhead_m": round(r.deadhead_m, 1),
                        "loc_err_cm": r.loc_err_cm,
                        "amcl_updates": r.amcl_updates,
                        "fault": r.fault,
                    }
                    for r in self.robots.values()
                ],
                "orders": [
                    {
                        "id": o.order_id,
                        "pickup": o.pickup,
                        "dropoff": o.dropoff,
                        "priority": o.priority,
                        "status": o.status,
                        "robot": o.assigned_robot,
                    }
                    for o in self.orders[-24:]
                ],
                "logs": list(self.event_log[-15:]),
                "dynamic_obstacle": (
                    {"x": round(self.dynamic_obstacle[0], 3), "y": round(self.dynamic_obstacle[1], 3)}
                    if self.dynamic_obstacle is not None
                    else None
                ),
                "vda5050": {
                    "orders": self.vda_last_orders,
                    "states": self.vda_last_states,
                },
            }

    def _save_benchmark_report(self, timed_out: bool) -> None:
        kpi = self.get_kpi_snapshot()
        kpi["timed_out"] = timed_out
        if self.benchmark_out:
            self.benchmark_out.parent.mkdir(parents=True, exist_ok=True)
            self.benchmark_out.write_text(json.dumps(kpi, indent=2), encoding="utf-8")
        print("\n=== BENCHMARK KPI ===")
        print(json.dumps(kpi, indent=2))

    def _start_http_server(self, port: int) -> None:
        dashboard_html = PROJECT_ROOT / "dashboard" / "index.html"
        fms_node = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, format, *args):
                return  # Silence per-request stdout spam

            def _send_json(self, payload: dict, code: int = 200) -> None:
                body = json.dumps(payload).encode("utf-8")
                self.send_response(code)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)

            def do_GET(self) -> None:
                if self.path in ("/", "/index.html"):
                    if dashboard_html.exists():
                        data = dashboard_html.read_bytes()
                        self.send_response(200)
                        self.send_header("Content-Type", "text/html; charset=utf-8")
                        self.send_header("Content-Length", str(len(data)))
                        self.end_headers()
                        self.wfile.write(data)
                    else:
                        self.send_error(404, "dashboard/index.html not found")
                elif self.path == "/api/state":
                    self._send_json(fms_node.get_full_state())
                else:
                    self.send_error(404)

            def do_POST(self) -> None:
                length = int(self.headers.get("Content-Length", "0"))
                raw = self.rfile.read(length).decode("utf-8") if length > 0 else "{}"
                body = json.loads(raw or "{}")
                if self.path == "/api/order":
                    with fms_node._lock:
                        order = fms_node.add_order(
                            body.get("pickup"),
                            body.get("dropoff"),
                            priority=str(body.get("priority", "normal")),
                        )
                    self._send_json(
                        {
                            "ok": True,
                            "order_id": order.order_id,
                            "pickup": order.pickup,
                            "dropoff": order.dropoff,
                            "priority": order.priority,
                        }
                    )
                elif self.path == "/api/fault":
                    rid = body.get("robot_id", "")
                    state = fms_node.toggle_fault(rid)
                    self._send_json({"ok": True, "robot_id": rid, "fault": state})
                else:
                    self.send_error(404)

        self.httpd = ThreadingHTTPServer(("0.0.0.0", port), Handler)
        t = threading.Thread(target=self.httpd.serve_forever, daemon=True)
        t.start()
        self.get_logger().info(f"Live Fleet Dashboard running at http://localhost:{port}")


def main() -> None:
    parser = argparse.ArgumentParser(description="Warehouse Multi-Robot FMS Server")
    parser.add_argument("--config", default=str(PROJECT_ROOT / "config" / "warehouse_graph.yaml"))
    parser.add_argument("--robots", type=int, default=4, help="Number of robots (1..8)")
    parser.add_argument("--dispatch", default="nearest", choices=TaskDispatcher.POLICIES)
    parser.add_argument("--traffic", default="zone_lock", choices=TrafficManager.POLICIES)
    parser.add_argument("--max-linear", type=float, default=0.85, help="Max robot speed [m/s] (use 0.25 for Isaac Waffle Pi)")
    parser.add_argument("--no-auto-orders", action="store_true", help="Disable periodic random orders")
    parser.add_argument("--benchmark", action="store_true", help="Run fixed benchmark and exit")
    parser.add_argument("--scenario", default="default10", choices=("default10", "burst20"))
    parser.add_argument("--proactive-charge", action="store_true", help="Proactively charge idle robots below 50%")
    parser.add_argument("--benchmark-out", default="", help="Path to save benchmark KPI JSON")
    parser.add_argument("--timeout", type=float, default=180.0, help="Benchmark timeout [s]")
    parser.add_argument("--port", type=int, default=8080, help="Web dashboard HTTP port (0 to disable)")
    parser.add_argument("--localization", default="gt", choices=("gt", "amcl"), help="Pose source: gt or amcl (sensor-based)")
    args = parser.parse_args()

    graph = WarehouseGraph(args.config)
    rclpy.init()
    node = WarehouseFMSNode(
        graph=graph,
        num_robots=args.robots,
        dispatch_policy=args.dispatch,
        traffic_policy=args.traffic,
        max_linear=args.max_linear,
        auto_orders=not args.no_auto_orders,
        benchmark_mode=args.benchmark,
        scenario=args.scenario,
        proactive_charge=args.proactive_charge,
        benchmark_out=Path(args.benchmark_out) if args.benchmark_out else None,
        benchmark_timeout=args.timeout,
        http_port=0 if args.benchmark else args.port,
        localization=args.localization,
    )

    try:
        while rclpy.ok() and not node.finished:
            rclpy.spin_once(node, timeout_sec=0.05)
    except KeyboardInterrupt:
        pass
    finally:
        if node.httpd:
            node.httpd.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
