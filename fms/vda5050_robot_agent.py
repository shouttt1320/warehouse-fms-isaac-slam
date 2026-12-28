#!/usr/bin/env python3
"""On-Robot VDA 5050 v2.0 MQTT Agent Bridge (MQTT <-> ROS 2).

Acts as the decentralized AMR-side VDA 5050 client:
  - Connects to an MQTT broker (Mosquitto) with one independent MQTT client per robot,
    each registering a VDA 5050 Last Will & Testament (LWT: CONNECTIONBROKEN).
  - Subscribes to:
      * MQTT uagv/v2/WarehouseLab/{rid}/order          (executes ONLY Base released=True nodes!)
      * MQTT uagv/v2/WarehouseLab/{rid}/instantActions (stopPause / startPause / cancelOrder)
      * ROS 2 /{rid}/amcl_pose + /{rid}/odom (AMCL mode) or /{rid}/pose (GT/Sim2D mode)
  - Publishes to:
      * ROS 2 /{rid}/cmd_vel  (smooth differential-drive Go-to-Goal toward released Base nodes)
      * MQTT uagv/v2/WarehouseLab/{rid}/state      (5 Hz + immediate on node arrival)
      * MQTT uagv/v2/WarehouseLab/{rid}/connection (ONLINE / OFFLINE / LWT CONNECTIONBROKEN)

If FMS or MQTT disconnects, the robot automatically stops safely at the end of its
released Base nodes (true VDA 5050 Fail-Safe).
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import threading
import time
from dataclasses import dataclass, field
from pathlib import Path

import paho.mqtt.client as mqtt
import rclpy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

FMS_DIR = Path(__file__).resolve().parent
PROJECT_ROOT = FMS_DIR.parent
sys.path.insert(0, str(FMS_DIR))

from robot_controller import compute_go_to_goal
from vda5050_adapter import VDA5050Builder
from warehouse_graph import WarehouseGraph


def quat_to_yaw(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def _make_mqtt_client(client_id: str) -> mqtt.Client:
    """Create paho-mqtt Client compatible with both v1.x and v2.x APIs."""
    if hasattr(mqtt, "CallbackAPIVersion"):
        return mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id=client_id)
    return mqtt.Client(client_id=client_id)


@dataclass
class OnboardRobotState:
    robot_id: str
    last_node_id: str
    x: float = 0.0
    y: float = 0.0
    yaw: float = 0.0
    pose_received: bool = False
    # Smooth AMCL + 60Hz Odom fusion
    odom_x: float = 0.0
    odom_y: float = 0.0
    odom_yaw: float = 0.0
    odom_received: bool = False
    map_to_odom_dx: float = 0.0
    map_to_odom_dy: float = 0.0
    map_to_odom_dyaw: float = 0.0
    amcl_updates: int = 0
    amcl_std_cm: float | None = None
    # Active VDA 5050 Order Base (released=True nodes ONLY!)
    order_id: str = ""
    order_update_id: int = 0
    base_nodes: list[dict] = field(default_factory=list)
    paused: bool = False
    driving: bool = False
    battery: float = 100.0
    last_state_pub_t: float = 0.0
    # Optional Nav2 NavigateToPose Action state
    nav2_goal_node: str | None = None
    nav2_goal_handle: object | None = None
    nav2_goal_sent_t: float = 0.0
    nav2_succeeded: bool = False


class VDA5050RobotAgentNode(Node):
    def __init__(
        self,
        graph: WarehouseGraph,
        robot_ids: list[str],
        localization: str,
        max_linear: float,
        mqtt_host: str,
        mqtt_port: int,
        nav2_robots: set[str] | None = None,
    ) -> None:
        super().__init__("vda5050_robot_agent")
        self.graph = graph
        self.localization = localization
        self.max_linear = max_linear
        self.mqtt_host = mqtt_host
        self.mqtt_port = mqtt_port
        self.nav2_robots: set[str] = set(nav2_robots or ())
        self.vda = VDA5050Builder(map_id="warehouse_oneway" if graph.is_directed else "warehouse_twoway")

        self._lock = threading.Lock()
        self.agents: dict[str, OnboardRobotState] = {}
        self.cmd_pubs: dict[str, object] = {}
        self.nav2_clients: dict[str, ActionClient] = {}
        self.mqtt_clients: dict[str, mqtt.Client] = {}

        spawn_lookup = {sp["id"]: sp["node"] for sp in graph.spawns}
        amcl_qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        for rid in robot_ids:
            start_node = spawn_lookup.get(rid, next(iter(graph.nodes)))
            gn = graph.nodes[start_node]
            self.agents[rid] = OnboardRobotState(
                robot_id=rid,
                last_node_id=start_node,
                x=float(gn.x),
                y=float(gn.y),
            )
            self.cmd_pubs[rid] = self.create_publisher(Twist, f"/{rid}/cmd_vel", 10)
            if rid in self.nav2_robots:
                self.nav2_clients[rid] = ActionClient(self, NavigateToPose, f"/{rid}/navigate_to_pose")

            if self.localization == "amcl":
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
            else:
                self.create_subscription(
                    PoseStamped,
                    f"/{rid}/pose",
                    lambda msg, r=rid: self._pose_cb(r, msg),
                    10,
                )

            self._start_mqtt_client(rid)

        self.create_timer(1.0 / 15.0, self._control_tick)
        self.get_logger().info(
            f"VDA 5050 MQTT Robot Agent active for {robot_ids} -> {mqtt_host}:{mqtt_port} "
            f"(loc={localization}, nav2={sorted(self.nav2_robots)})"
        )

    def _start_mqtt_client(self, rid: str) -> None:
        client = _make_mqtt_client(f"vda5050_amr_{rid}")
        conn_topic = VDA5050Builder.topic(rid, "connection")
        order_topic = VDA5050Builder.topic(rid, "order")
        instant_topic = VDA5050Builder.topic(rid, "instantActions")

        # Register VDA 5050 LWT so broker broadcasts CONNECTIONBROKEN if this agent dies unexpectedly!
        lwt_payload = json.dumps(self.vda.build_connection(rid, "CONNECTIONBROKEN"))
        client.will_set(conn_topic, payload=lwt_payload, qos=1, retain=True)

        def on_connect(cli, userdata, flags, reason_code, properties=None):
            cli.subscribe([(order_topic, 1), (instant_topic, 1)])
            online_payload = json.dumps(self.vda.build_connection(rid, "ONLINE"))
            cli.publish(conn_topic, payload=online_payload, qos=1, retain=True)
            self.get_logger().info(f"[MQTT] {rid} ONLINE -> subscribed {order_topic}")

        def on_message(cli, userdata, msg):
            try:
                payload = json.loads(msg.payload.decode("utf-8"))
            except Exception:
                return
            if msg.topic == order_topic:
                self._handle_order(rid, payload)
            elif msg.topic == instant_topic:
                self._handle_instant_action(rid, payload)

        client.on_connect = on_connect
        client.on_message = on_message
        client.connect(self.mqtt_host, self.mqtt_port, keepalive=10)
        client.loop_start()
        self.mqtt_clients[rid] = client

    def _handle_order(self, rid: str, payload: dict) -> None:
        with self._lock:
            ag = self.agents[rid]
            ag.order_id = str(payload.get("orderId", ""))
            ag.order_update_id = int(payload.get("orderUpdateId", 0))
            # VDA 5050 Safety Rule: robot may ONLY execute released (Base) nodes!
            nodes = payload.get("nodes", [])
            base = [n for n in nodes if n.get("released", False)]
            # Drop leading node if robot is already at last_node_id
            while base and base[0].get("nodeId") == ag.last_node_id and len(base) > 1:
                base.pop(0)
            ag.base_nodes = base

    def _handle_instant_action(self, rid: str, payload: dict) -> None:
        with self._lock:
            ag = self.agents[rid]
            for act in payload.get("actions", []):
                atype = act.get("actionType", "")
                if atype == "stopPause":
                    ag.paused = True
                    ag.driving = False
                    self._cancel_nav2_goal_locked(ag)
                    self.get_logger().info(f"[MQTT InstantAction] {rid} stopPause (E-Stop)")
                elif atype == "startPause":
                    ag.paused = False
                    self.get_logger().info(f"[MQTT InstantAction] {rid} startPause (Resumed)")
                elif atype == "cancelOrder":
                    ag.base_nodes.clear()
                    ag.order_id = ""
                    ag.driving = False
                    self._cancel_nav2_goal_locked(ag)

    def _pose_cb(self, rid: str, msg: PoseStamped) -> None:
        with self._lock:
            ag = self.agents[rid]
            ag.x = float(msg.pose.position.x)
            ag.y = float(msg.pose.position.y)
            ag.yaw = quat_to_yaw(msg.pose.orientation)
            ag.pose_received = True

    def _amcl_cb(self, rid: str, msg: PoseWithCovarianceStamped) -> None:
        with self._lock:
            ag = self.agents[rid]
            ax = float(msg.pose.pose.position.x)
            ay = float(msg.pose.pose.position.y)
            ayaw = quat_to_yaw(msg.pose.pose.orientation)
            ag.x, ag.y, ag.yaw = ax, ay, ayaw
            ag.pose_received = True
            ag.amcl_updates += 1
            cov = msg.pose.covariance
            if len(cov) >= 8:
                var_xy = max(0.0, float(cov[0])) + max(0.0, float(cov[7]))
                ag.amcl_std_cm = round(math.sqrt(var_xy) * 100.0, 1)
            if ag.odom_received:
                dyaw = math.atan2(math.sin(ayaw - ag.odom_yaw), math.cos(ayaw - ag.odom_yaw))
                c, s = math.cos(dyaw), math.sin(dyaw)
                ag.map_to_odom_dyaw = dyaw
                ag.map_to_odom_dx = ax - (ag.odom_x * c - ag.odom_y * s)
                ag.map_to_odom_dy = ay - (ag.odom_x * s + ag.odom_y * c)

    def _odom_cb(self, rid: str, msg: Odometry) -> None:
        with self._lock:
            ag = self.agents[rid]
            ox = float(msg.pose.pose.position.x)
            oy = float(msg.pose.pose.position.y)
            oyaw = quat_to_yaw(msg.pose.pose.orientation)
            ag.odom_x, ag.odom_y, ag.odom_yaw = ox, oy, oyaw
            ag.odom_received = True
            if ag.amcl_updates > 0:
                c, s = math.cos(ag.map_to_odom_dyaw), math.sin(ag.map_to_odom_dyaw)
                ag.x = ag.map_to_odom_dx + (ox * c - oy * s)
                ag.y = ag.map_to_odom_dy + (ox * s + oy * c)
                ag.yaw = math.atan2(
                    math.sin(oyaw + ag.map_to_odom_dyaw),
                    math.cos(oyaw + ag.map_to_odom_dyaw),
                )
                ag.pose_received = True

    def _cancel_nav2_goal_locked(self, ag: OnboardRobotState) -> None:
        if ag.nav2_goal_handle is not None:
            try:
                ag.nav2_goal_handle.cancel_goal_async()
            except Exception:
                pass
        ag.nav2_goal_handle = None
        ag.nav2_goal_node = None
        ag.nav2_succeeded = False

    def _send_nav2_goal_locked(self, rid: str, ag: OnboardRobotState, tgt_id: str, tx: float, ty: float) -> None:
        cli = self.nav2_clients.get(rid)
        if cli is None or not cli.server_is_ready():
            return
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(tx)
        goal.pose.pose.position.y = float(ty)
        yaw = math.atan2(ty - ag.y, tx - ag.x)
        goal.pose.pose.orientation.z = math.sin(0.5 * yaw)
        goal.pose.pose.orientation.w = math.cos(0.5 * yaw)

        ag.nav2_goal_node = tgt_id
        ag.nav2_goal_sent_t = time.monotonic()
        ag.nav2_succeeded = False
        fut = cli.send_goal_async(goal)

        def _on_goal_resp(f, r_id=rid, node_id=tgt_id):
            try:
                gh = f.result()
            except Exception:
                return
            with self._lock:
                a = self.agents[r_id]
                if a.nav2_goal_node != node_id:
                    return
                if not gh.accepted:
                    a.nav2_goal_node = None
                    return
                a.nav2_goal_handle = gh
                res_fut = gh.get_result_async()

                def _on_res(rf, r2=r_id, n2=node_id):
                    with self._lock:
                        a2 = self.agents[r2]
                        if a2.nav2_goal_node == n2:
                            a2.nav2_succeeded = True

                res_fut.add_done_callback(_on_res)

        fut.add_done_callback(_on_goal_resp)
        self.get_logger().info(f"[Nav2] {rid} NavigateToPose -> {tgt_id} ({tx:.2f}, {ty:.2f})")

    def _publish_cmd(self, rid: str, vx: float, wz: float) -> None:
        t = Twist()
        t.linear.x = float(vx)
        t.angular.z = float(wz)
        self.cmd_pubs[rid].publish(t)

    def _publish_mqtt_state(self, ag: OnboardRobotState) -> None:
        state_name = "FAULT" if ag.paused else ("TO_PICKUP" if ag.driving else "IDLE")
        payload = self.vda.build_state(
            robot_id=ag.robot_id,
            order_id=ag.order_id,
            last_node_id=ag.last_node_id,
            state_name=state_name,
            x=ag.x,
            y=ag.y,
            yaw=ag.yaw,
            battery=ag.battery,
            fault=ag.paused,
        )
        if ag.amcl_std_cm is not None:
            # VDA 5050 v2.0 standard localizationScore (1.0=perfect, 0.0>=50cm std) + raw std_cm
            payload["agvPosition"]["localizationScore"] = round(max(0.0, 1.0 - ag.amcl_std_cm / 50.0), 3)
            payload["agvPosition"]["localizationStdCm"] = ag.amcl_std_cm
        topic = VDA5050Builder.topic(ag.robot_id, "state")
        self.mqtt_clients[ag.robot_id].publish(topic, payload=json.dumps(payload), qos=0)

    def _control_tick(self) -> None:
        now = time.monotonic()
        with self._lock:
            for rid, ag in self.agents.items():
                if not ag.pose_received:
                    self._publish_cmd(rid, 0.0, 0.0)
                    continue

                arrived_now = False
                use_nav2 = rid in self.nav2_clients
                if ag.paused or not ag.base_nodes:
                    ag.driving = False
                    if use_nav2:
                        self._cancel_nav2_goal_locked(ag)
                    self._publish_cmd(rid, 0.0, 0.0)
                else:
                    tgt = ag.base_nodes[0]
                    tgt_id = str(tgt.get("nodeId", ag.last_node_id))
                    tpos = tgt.get("nodePosition", {})
                    tx, ty = float(tpos.get("x", ag.x)), float(tpos.get("y", ag.y))
                    if use_nav2:
                        dist = math.hypot(tx - ag.x, ty - ag.y)
                        if dist <= 0.32 or ag.nav2_succeeded:
                            ag.last_node_id = tgt_id
                            ag.base_nodes.pop(0)
                            self._cancel_nav2_goal_locked(ag)
                            ag.driving = len(ag.base_nodes) > 0
                            arrived_now = True
                        else:
                            ag.driving = True
                            if ag.nav2_goal_node != tgt_id and (now - ag.nav2_goal_sent_t) >= 0.8:
                                self._cancel_nav2_goal_locked(ag)
                                self._send_nav2_goal_locked(rid, ag, tgt_id, tx, ty)
                    else:
                        vx, wz, reached = compute_go_to_goal(
                            ag.x, ag.y, ag.yaw, tx, ty, max_linear=self.max_linear
                        )
                        if reached:
                            ag.last_node_id = tgt_id
                            ag.base_nodes.pop(0)
                            ag.driving = len(ag.base_nodes) > 0
                            self._publish_cmd(rid, 0.0, 0.0)
                            arrived_now = True
                        else:
                            ag.driving = True
                            self._publish_cmd(rid, vx, wz)

                if arrived_now or (now - ag.last_state_pub_t) >= 0.15:
                    ag.last_state_pub_t = now
                    self._publish_mqtt_state(ag)

    def shutdown_mqtt(self) -> None:
        for rid, cli in self.mqtt_clients.items():
            try:
                conn_topic = VDA5050Builder.topic(rid, "connection")
                cli.publish(conn_topic, payload=json.dumps(self.vda.build_connection(rid, "OFFLINE")), qos=1, retain=True)
                cli.loop_stop()
                cli.disconnect()
            except Exception:
                pass


def main() -> None:
    parser = argparse.ArgumentParser(description="On-Robot VDA 5050 v2.0 MQTT Agent Bridge")
    parser.add_argument("--config", default=str(PROJECT_ROOT / "config" / "warehouse_realistic.yaml"))
    parser.add_argument("--robots", type=int, default=3, help="Number of robot agents to spawn")
    parser.add_argument("--robot-id", default="", help="Optional single robot ID (e.g. robot_2) for isolated LWT test")
    parser.add_argument("--localization", default="gt", choices=("gt", "amcl"))
    parser.add_argument("--max-linear", type=float, default=0.55)
    parser.add_argument("--mqtt-host", default="localhost")
    parser.add_argument("--mqtt-port", type=int, default=1883)
    parser.add_argument("--nav2-robots", default="", help="Comma-separated robot IDs controlled via Nav2 NavigateToPose (or 'all')")
    args = parser.parse_args()

    graph = WarehouseGraph(args.config)
    robot_ids = [args.robot_id] if args.robot_id else [sp["id"] for sp in graph.spawns[: args.robots]]
    if args.nav2_robots.strip().lower() == "all":
        nav2_set = set(robot_ids)
    else:
        nav2_set = {r.strip() for r in args.nav2_robots.split(",") if r.strip()}

    rclpy.init()
    node = VDA5050RobotAgentNode(
        graph=graph,
        robot_ids=robot_ids,
        localization=args.localization,
        max_linear=args.max_linear,
        mqtt_host=args.mqtt_host,
        mqtt_port=args.mqtt_port,
        nav2_robots=nav2_set,
    )
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown_mqtt()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
