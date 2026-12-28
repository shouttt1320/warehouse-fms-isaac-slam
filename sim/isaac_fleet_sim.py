#!/usr/bin/env python3
"""Isaac Sim 6.2 Multi-Robot Warehouse Fleet Simulator (Industrial Lift AMR or Waffle Pi).

Supports two visual/robot modes on the exact same ROS 2 FMS contract:
  - Realistic mode (--realistic --robot amr):
      * 3-tier steel pallet racks + wooden pallets + cardboard boxes
      * Roller conveyor Inbound/Outbound stations + traffic cones
      * Wall-mounted charging docking stations + yellow safety floor lanes
      * Industrial Lift AMR (0.78m x 0.56m, LED status strip, live cargo box!)
      * Safety-vest warehouse worker + hand-cart dynamic obstacle (--dynamic-obstacle)
  - Basic mode (--robot waffle):
      * Reuses cached TurtleBot3 Waffle Pi USD + simple rack blocks

Usage:
    /home/jw/isaacsim/python.sh sim/isaac_fleet_sim.py --config config/warehouse_realistic.yaml --realistic --robot amr --robots 4 --dynamic-obstacle
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

from isaacsim import SimulationApp

PROJECT_ROOT = Path(__file__).resolve().parent.parent
SIM_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(PROJECT_ROOT / "fms"))
sys.path.insert(0, str(SIM_DIR))

from amr_builder import AMR_WHEEL_BASE, AMR_WHEEL_RADIUS, ROBOT_ACCENT_COLORS, build_industrial_amr
from odom_noise import WheelOdometryEstimator
from warehouse_graph import WarehouseGraph
from warehouse_props import build_realistic_warehouse, build_worker_obstacle

DEFAULT_WAFFLE_USD = Path(
    "/home/jw/Documents/PersonalProjects/SLAM/sim/usd/turtlebot3_waffle_pi/"
    "turtlebot3_waffle_pi_resolved/turtlebot3_waffle_pi_resolved.usda"
)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Isaac Sim 6.2 Multi-Robot Warehouse Simulator")
    parser.add_argument("--config", default=str(PROJECT_ROOT / "config" / "warehouse_realistic.yaml"))
    parser.add_argument("--robots", type=int, default=3, help="Number of robots (1..6)")
    parser.add_argument("--robot", default="amr", choices=("amr", "waffle"), help="Robot model: amr (Industrial Lift AMR) or waffle")
    parser.add_argument("--realistic", action="store_true", help="Build full 3D realistic warehouse props")
    parser.add_argument("--robot-usd", default=str(DEFAULT_WAFFLE_USD))
    parser.add_argument("--dynamic-obstacle", action="store_true", help="Spawn patrolling warehouse worker obstacle")
    parser.add_argument("--unexpected-box", action="store_true", help="Spawn unmapped cargo crate on aisle edge to test Nav2 LiDAR obstacle avoidance")
    parser.add_argument("--sensors", action="store_true", help="Enable RTX 2D LiDAR (/scan) + noisy wheel odom + /clock for SLAM/AMCL")
    parser.add_argument("--slam-map", action="store_true", help="Single-robot SLAM mapping mode (/scan, /odom, /cmd_vel, odom->base_footprint)")
    parser.add_argument("--odom-noise", default="low", choices=("off", "low", "high"), help="Wheel odometry noise preset")
    parser.add_argument("--draw-lidar", action="store_true", help="Draw 3D RTX LiDAR hit points in Isaac Sim viewport")
    parser.add_argument("--start-paused", action="store_true", help="Start simulation paused so user can arrange windows/camera before clicking Play")
    parser.add_argument("--save-usd", default="", help="Optional path to save generated warehouse USD")
    parser.add_argument("--headless", action="store_true")
    parser.add_argument("--max-steps", type=int, default=0)
    args, _ = parser.parse_known_args()
    if args.slam_map:
        args.robots = 1
        args.sensors = True
    return args


def _add_box(stage, path: str, center, size, color, collide: bool = True) -> None:
    from pxr import Gf, UsdGeom, UsdPhysics

    cube = UsdGeom.Cube.Define(stage, path)
    cube.CreateSizeAttr(1.0)
    cube.CreateDisplayColorAttr([Gf.Vec3f(*color)])
    xf = UsdGeom.Xformable(cube.GetPrim())
    xf.ClearXformOpOrder()
    xf.AddTranslateOp().Set(Gf.Vec3d(*center))
    xf.AddScaleOp().Set(Gf.Vec3f(*size))
    if collide:
        UsdPhysics.CollisionAPI.Apply(cube.GetPrim())


def _find_articulation_root(stage, root_path: str) -> str:
    from pxr import UsdPhysics

    for prim in stage.Traverse():
        p = str(prim.GetPath())
        if p.startswith(root_path) and prim.HasAPI(UsdPhysics.ArticulationRootAPI):
            return p
    return root_path


def _apply_caster_friction(stage, robot_root: str) -> None:
    from pxr import UsdPhysics, UsdShade

    def _bind(prim_path: str, mat_path: str, mu: float) -> None:
        mat = UsdShade.Material.Define(stage, mat_path)
        pm = UsdPhysics.MaterialAPI.Apply(mat.GetPrim())
        pm.CreateStaticFrictionAttr(mu)
        pm.CreateDynamicFrictionAttr(mu)
        pm.CreateRestitutionAttr(0.0)
        for p in stage.Traverse():
            ps = str(p.GetPath())
            if (ps == prim_path or ps.startswith(prim_path + "/")) and p.HasAPI(UsdPhysics.CollisionAPI):
                UsdShade.MaterialBindingAPI.Apply(p).Bind(mat, UsdShade.Tokens.weakerThanDescendants, "physics")

    for prim in stage.Traverse():
        ps = str(prim.GetPath())
        if not ps.startswith(robot_root):
            continue
        name = prim.GetName()
        if name in ("caster_back_left_link", "caster_back_right_link"):
            _bind(ps, f"{robot_root}/Mat_Zero_{name}", 0.0)
        elif name in ("wheel_left_link", "wheel_right_link"):
            _bind(ps, f"{robot_root}/Mat_Grip_{name}", 1.2)


def _read_laser_scan_metadata(prim, near_m: float = 0.52, far_m: float = 10.0) -> dict[str, float | list[float]]:
    rotation_rate = float(prim.GetAttribute("omni:sensor:Core:scanRateBaseHz").Get() or 10.0)
    return {
        "horizontalFov": 360.0,
        "horizontalResolution": 1.0,
        "depthRange": [near_m, far_m],
        "rotationRate": rotation_rate,
        "azimuthRange": [-180.0, 180.0],
    }


def _sim_time_to_stamp(sim_time: float):
    from builtin_interfaces.msg import Time

    sec = int(math.floor(sim_time))
    st = Time()
    st.sec = sec
    st.nanosec = int((sim_time - sec) * 1e9)
    return st


def main() -> None:
    args = parse_args()
    graph = WarehouseGraph(args.config)
    robot_usd = Path(args.robot_usd)
    if args.robot == "waffle" and not robot_usd.exists():
        raise FileNotFoundError(
            f"Waffle Pi USD not found at {robot_usd}. "
            "Use --robot amr (100% local) or run SLAM/sim/build_assets.py first."
        )

    sim_cfg = {"headless": args.headless}
    if args.sensors:
        sim_cfg["renderer"] = "RaytracedLighting"
    simulation_app = SimulationApp(sim_cfg)

    import isaacsim.core.experimental.utils.app as app_utils
    import isaacsim.core.experimental.utils.prim as prim_utils
    import isaacsim.core.experimental.utils.stage as stage_utils
    import numpy as np
    import omni.timeline
    import omni.usd
    from isaacsim.core.experimental.objects import DistantLight, DomeLight, GroundPlane
    from isaacsim.core.experimental.prims import Articulation
    from isaacsim.core.simulation_manager import SimulationManager
    from isaacsim.robot.experimental.wheeled_robots.controllers import DifferentialController
    from isaacsim.sensors.experimental.rtx import Lidar, LidarSensor
    from pxr import Gf, UsdGeom, UsdPhysics

    app_utils.enable_extension("isaacsim.ros2.bridge")
    simulation_app.update()

    import rclpy
    from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from rosgraph_msgs.msg import Clock
    from std_msgs.msg import Bool, String
    from tf2_msgs.msg import TFMessage

    debug_draw = None
    if not args.headless:
        try:
            from isaacsim.util.debug_draw import _debug_draw

            debug_draw = _debug_draw.acquire_debug_draw_interface()
        except Exception:
            debug_draw = None

    omni.usd.get_context().new_stage()
    simulation_app.update()
    stage = omni.usd.get_context().get_stage()
    stage_utils.set_stage_up_axis("Z")
    stage_utils.set_stage_units(meters_per_unit=1.0)
    # Note: SimulationManager.setup_simulation() creates the PhysicsScene automatically.
    # Defining a second UsdPhysics.Scene breaks RTX LiDAR Replicator ticking!

    GroundPlane("/World/GroundPlane")
    DistantLight("/World/DistantLight").set_intensities(intensities=[2600.0])
    DomeLight("/World/DomeLight").set_intensities(intensities=[550.0])

    # Build warehouse environment (realistic 3D props vs simple blocks)
    if args.realistic:
        build_realistic_warehouse(stage, graph)
    else:
        w, h, t, wh = graph.width, graph.height, 0.2, 1.5
        wall_col = (0.68, 0.72, 0.78)
        _add_box(stage, "/World/Warehouse/Wall_S", (w / 2, 0.0, wh / 2), (w + t, t, wh), wall_col)
        _add_box(stage, "/World/Warehouse/Wall_N", (w / 2, h, wh / 2), (w + t, t, wh), wall_col)
        _add_box(stage, "/World/Warehouse/Wall_W", (0.0, h / 2, wh / 2), (t, h, wh), wall_col)
        _add_box(stage, "/World/Warehouse/Wall_E", (w, h / 2, wh / 2), (t, h, wh), wall_col)
        for r in graph.racks:
            _add_box(
                stage,
                f"/World/Warehouse/{r['name']}",
                (float(r["cx"]), float(r["cy"]), float(r["sz"]) / 2.0),
                (float(r["sx"]), float(r["sy"]), float(r["sz"])),
                (0.78, 0.48, 0.24),
            )
        zone_colors = {"pickup": (0.2, 0.55, 0.95), "dropoff": (0.2, 0.8, 0.45), "charger": (0.95, 0.78, 0.2)}
        for nid, node in graph.nodes.items():
            if node.node_type in zone_colors:
                _add_box(stage, f"/World/Warehouse/Zone_{nid}", (node.x, node.y, 0.004), (0.9, 0.9, 0.008), zone_colors[node.node_type], collide=False)

    # Optional moving dynamic worker obstacle
    dyn_prim = None
    if args.dynamic_obstacle:
        if args.realistic:
            dyn_prim = build_worker_obstacle(stage, "/World/Warehouse/DynamicWorker", 10.0, 7.0)
        else:
            _add_box(stage, "/World/Warehouse/DynamicWorker", (10.0, 7.0, 0.55), (0.55, 0.55, 1.1), (0.92, 0.22, 0.22), collide=True)
            dyn_prim = stage.GetPrimAtPath("/World/Warehouse/DynamicWorker")

    # Optional unmapped unexpected cargo crate (NOT in saved SLAM map -> tests real-time Nav2 LiDAR Costmap avoidance!)
    if args.unexpected_box:
        _add_box(stage, "/World/Warehouse/UnexpectedCrate", (7.6, 1.45, 0.42), (0.44, 0.44, 0.84), (0.98, 0.42, 0.08), collide=True)
        print("[isaac_fleet] Spawned unmapped UnexpectedCrate at (7.6, 1.45) for Nav2 obstacle avoidance test")

    # Spawn N robots (Industrial Lift AMR or Waffle Pi)
    if args.slam_map:
        spawns = [{"id": "robot_1", "node": "W_MID" if "W_MID" in graph.nodes else graph.spawns[0]["node"]}]
    else:
        spawns = graph.spawns[: args.robots]
    robots: dict[str, Articulation] = {}
    cargo_prims: dict[str, object] = {}
    lidar_objs: dict[str, object] = {}
    lidar_sensors: dict[str, object] = {}
    odom_estimators: dict[str, WheelOdometryEstimator] = {}
    spawn_xy_map: dict[str, tuple[float, float]] = {}
    wheel_dofs: dict[str, np.ndarray] = {}
    wheel_names = ["wheel_left_joint", "wheel_right_joint"]

    if args.robot == "amr":
        wheel_r, wheel_b = AMR_WHEEL_RADIUS, AMR_WHEEL_BASE
        diff_ctrl = DifferentialController(wheel_radius=wheel_r, wheel_base=wheel_b)
        max_lin, max_ang = 0.65, 1.8
    else:
        wheel_r, wheel_b = 0.033, 0.288
        diff_ctrl = DifferentialController(wheel_radius=wheel_r, wheel_base=wheel_b)
        max_lin, max_ang = 0.26, 1.8

    for idx, sp in enumerate(spawns):
        rid = sp["id"]
        n = graph.nodes[sp["node"]]
        spawn_xy_map[rid] = (float(n.x), float(n.y))
        root_path = f"/World/{rid}"
        if args.robot == "amr":
            art_path, cargo_path = build_industrial_amr(stage, root_path, (n.x, n.y), robot_index=idx)
            simulation_app.update()
            robots[rid] = Articulation(art_path)
            cargo_prims[rid] = stage.GetPrimAtPath(cargo_path)
            lidar_parent = art_path
        else:
            stage_utils.add_reference_to_stage(usd_path=str(robot_usd), path=root_path)
            prim = stage.GetPrimAtPath(root_path)
            if prim.IsValid():
                if prim.GetVariantSets().HasVariantSet("Physics"):
                    prim.GetVariantSet("Physics").SetVariantSelection("physx")
                xf = UsdGeom.Xformable(prim)
                xf.ClearXformOpOrder()
                xf.AddTranslateOp().Set(Gf.Vec3d(n.x, n.y, 0.02))
            simulation_app.update()
            _apply_caster_friction(stage, root_path)
            art_path = _find_articulation_root(stage, root_path)
            robots[rid] = Articulation(art_path)
            lidar_parent = art_path

        if args.sensors:
            # Attach 2D RTX LiDAR at z=+0.58m above base_link (world z~0.665m):
            # cleanly above BOTH lift_deck (0.17m) and cargo box (0.53m) for 100% unobstructed 360 deg scans!
            lidar_objs[rid] = Lidar.create(
                path=f"{lidar_parent}/rtx_lidar_2d",
                config="Example_Rotary_2D",
                tick_rate=10.0,
                translations=[[0.0, 0.0, 0.58]],
            )
            odom_estimators[rid] = WheelOdometryEstimator(
                wheel_radius=wheel_r,
                wheel_base=wheel_b,
                noise_preset=args.odom_noise,
                seed=42 + idx * 17,
            )
        print(f"[isaac_fleet] Spawned {rid} ({args.robot}) at {sp['node']} ({n.x}, {n.y}) -> {art_path}")

    if args.save_usd:
        out_usd = Path(args.save_usd)
        out_usd.parent.mkdir(parents=True, exist_ok=True)
        omni.usd.get_context().save_as_stage(str(out_usd))
        print(f"[isaac_fleet] Saved scene USD -> {out_usd}")

    SimulationManager.setup_simulation(dt=1.0 / 60.0, device="cpu")
    simulation_app.update()

    # Attach ROS 2 LaserScan writers after SimulationManager setup
    if args.sensors:
        for rid, lidar in lidar_objs.items():
            lprim = prim_utils.get_prim_at_path(lidar.paths[0])
            near_attr = lprim.GetAttribute("omni:sensor:Core:nearRangeM")
            if near_attr.IsValid():
                near_attr.Set(0.52)
            far_attr = lprim.GetAttribute("omni:sensor:Core:farRangeM")
            if far_attr.IsValid():
                far_attr.Set(10.0)
            lsensor = LidarSensor(lidar, annotators=[])
            meta = _read_laser_scan_metadata(lprim, near_m=0.52, far_m=10.0)
            scan_topic = "scan" if args.slam_map else f"{rid}/scan"
            scan_frame = "lidar_link" if args.slam_map else f"{rid}/lidar_link"
            lsensor.attach_writer(
                "RtxLidarROS2PublishLaserScan",
                topicName=scan_topic,
                frameId=scan_frame,
                **meta,
            )
            if args.draw_lidar and not args.headless:
                lsensor.attach_writer("draw-point-cloud", color=[1.0, 0.25, 0.1, 1.0], size=0.05)
            lidar_sensors[rid] = lsensor
            print(f"[isaac_fleet] RTX 2D LiDAR attached: /{scan_topic} (frame={scan_frame}, range=0.52..10.0m)")

    rclpy.init()
    timeline = omni.timeline.get_timeline_interface()

    class IsaacFleetBridge(Node):
        def __init__(self) -> None:
            super().__init__("isaac_fleet_bridge")
            self.cmds: dict[str, tuple[float, float, float]] = {rid: (0.0, 0.0, 0.0) for rid in robots}
            self.carrying: dict[str, bool] = {rid: False for rid in robots}
            self.fleet_viz: dict[str, dict] = {}
            self.pose_pubs = {}
            self.gt_pose_pubs = {}
            self.odom_pubs = {}
            self.tf_pub = self.create_publisher(TFMessage, "/tf", 10)
            static_qos = QoSProfile(
                depth=10,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
            )
            self.tf_static_pub = self.create_publisher(TFMessage, "/tf_static", static_qos)
            self.clock_pub = self.create_publisher(Clock, "/clock", 10)
            self.dyn_pub = self.create_publisher(PoseStamped, "/warehouse/dynamic_obstacle", 10)
            self.create_subscription(String, "/warehouse/fleet_viz", self._viz_cb, 10)
            for rid in robots:
                self.pose_pubs[rid] = self.create_publisher(PoseStamped, f"/{rid}/pose", 10)
                self.gt_pose_pubs[rid] = self.create_publisher(PoseStamped, f"/{rid}/gt_pose", 10)
                odom_topic = "/odom" if args.slam_map else f"/{rid}/odom"
                cmd_topic = "/cmd_vel" if args.slam_map else f"/{rid}/cmd_vel"
                self.odom_pubs[rid] = self.create_publisher(Odometry, odom_topic, 10)
                self.create_subscription(Twist, cmd_topic, lambda msg, r=rid: self._cb(r, msg), 10)
                if args.slam_map:
                    # Also accept /{rid}/cmd_vel during scripted mapping tours
                    self.create_subscription(Twist, f"/{rid}/cmd_vel", lambda msg, r=rid: self._cb(r, msg), 10)
                self.create_subscription(Bool, f"/{rid}/carrying", lambda msg, r=rid: self._carry_cb(r, msg), 10)

        def _cb(self, rid: str, msg: Twist) -> None:
            vx = float(np.clip(msg.linear.x, -max_lin, max_lin))
            wz = float(np.clip(msg.angular.z, -max_ang, max_ang))
            self.cmds[rid] = (vx, wz, timeline.get_current_time())

        def _carry_cb(self, rid: str, msg: Bool) -> None:
            self.carrying[rid] = bool(msg.data)

        def _viz_cb(self, msg: String) -> None:
            try:
                self.fleet_viz = json.loads(msg.data)
            except Exception:
                pass

    ros_node = IsaacFleetBridge()
    app_utils.play()
    app_utils.update_app(steps=4)

    for rid, art in robots.items():
        wheel_dofs[rid] = art.get_dof_indices(wheel_names).numpy()
        if args.sensors:
            sx, sy = spawn_xy_map[rid]
            # Initialize wheel odom at world spawn (sx, sy, 0) so SLAM map & AMCL align 1:1 with warehouse coords!
            odom_estimators[rid].reset(sx, sy, 0.0)

    # Publish static TF: base_footprint -> lidar_link for every robot
    if args.sensors:
        st_tf = TFMessage()
        st_stamp = _sim_time_to_stamp(timeline.get_current_time())
        for rid in robots:
            t = TransformStamped()
            t.header.stamp = st_stamp
            t.header.frame_id = "base_footprint" if args.slam_map else f"{rid}/base_footprint"
            t.child_frame_id = "lidar_link" if args.slam_map else f"{rid}/lidar_link"
            t.transform.translation.x = 0.0
            t.transform.translation.y = 0.0
            t.transform.translation.z = 0.58 + wheel_r
            t.transform.rotation.w = 1.0
            st_tf.transforms.append(t)
        ros_node.tf_static_pub.publish(st_tf)

    if args.start_paused and not args.headless:
        # Pause timeline after scene & topics initialize so user can arrange windows/camera before recording!
        timeline.pause()
        print("[isaac_fleet] PAUSED — Arrange Isaac Sim & RViz2 windows, then click Play (▶) in Isaac Sim to start!", flush=True)

    last_carry_vis: dict[str, bool] = {rid: False for rid in robots}
    last_state_vis: dict[str, str] = {rid: "" for rid in robots}
    STATE_COLORS = {
        "TO_PICKUP": (0.15, 0.58, 1.0),    # Blue: going to pickup
        "LOADING": (0.15, 0.58, 1.0),
        "TO_DROPOFF": (0.15, 0.90, 0.45),  # Green: delivering cargo
        "UNLOADING": (0.15, 0.90, 0.45),
        "TO_CHARGER": (1.0, 0.80, 0.10),   # Yellow: going to charge
        "CHARGING": (1.0, 0.80, 0.10),
        "FAULT": (1.0, 0.18, 0.18),        # Red: fault
    }
    DEFAULT_STATE_COLOR = (0.65, 0.70, 0.78)  # Grey: IDLE / EVACUATING
    worker_y = 7.0
    worker_dir = 1.0
    worker_speed = 0.40  # Realistic cart-pushing walking speed [m/s]
    prev_sim_t = timeline.get_current_time()
    frame = 0
    try:
        while simulation_app.is_running():
            simulation_app.update()
            rclpy.spin_once(ros_node, timeout_sec=0.0)
            if not app_utils.is_playing():
                continue

            sim_t = timeline.get_current_time()
            step_dt = max(0.0, min(0.05, sim_t - prev_sim_t))
            prev_sim_t = sim_t
            stamp = _sim_time_to_stamp(sim_t)
            if args.sensors:
                clk = Clock()
                clk.clock = stamp
                ros_node.clock_pub.publish(clk)
            tf_msg = TFMessage()
            robot_xy_cache: list[tuple[float, float]] = []

            for rid, art in robots.items():
                vx, wz, last_t = ros_node.cmds[rid]
                if sim_t - last_t > 0.6:
                    vx, wz = 0.0, 0.0
                wvels = diff_ctrl.forward([vx, wz])
                targets = np.zeros(art.num_dofs, dtype=np.float32)
                for j, idx in enumerate(wheel_dofs[rid]):
                    targets[int(idx)] = float(wvels[j])
                art.set_dof_velocity_targets(targets)

                # Toggle cargo box visibility live on Industrial AMR (update parent + child meshes for Hydra)
                if rid in cargo_prims and ros_node.carrying[rid] != last_carry_vis[rid]:
                    last_carry_vis[rid] = ros_node.carrying[rid]
                    vis_token = UsdGeom.Tokens.inherited if last_carry_vis[rid] else UsdGeom.Tokens.invisible
                    c_prim = cargo_prims[rid]
                    UsdGeom.Imageable(c_prim).GetVisibilityAttr().Set(vis_token)
                    for child in c_prim.GetChildren():
                        UsdGeom.Imageable(child).GetVisibilityAttr().Set(vis_token)

                if args.sensors:
                    # Integrate noisy wheel odometry every physics step (60 Hz) for crisp SLAM/AMCL TF!
                    dof_pos = art.get_dof_positions().numpy()[0]
                    l_ang = float(dof_pos[int(wheel_dofs[rid][0])])
                    r_ang = float(dof_pos[int(wheel_dofs[rid][1])])
                    ox, oy, oyaw, ovx, owz = odom_estimators[rid].update(l_ang, r_ang, step_dt)
                    oq = odom_estimators[rid].yaw_to_quaternion(oyaw)

                    odom_frame = "odom" if args.slam_map else f"{rid}/odom"
                    base_frame = "base_footprint" if args.slam_map else f"{rid}/base_footprint"

                    od = Odometry()
                    od.header.stamp = stamp
                    od.header.frame_id = odom_frame
                    od.child_frame_id = base_frame
                    od.pose.pose.position.x = ox
                    od.pose.pose.position.y = oy
                    od.pose.pose.orientation.x = oq[0]
                    od.pose.pose.orientation.y = oq[1]
                    od.pose.pose.orientation.z = oq[2]
                    od.pose.pose.orientation.w = oq[3]
                    od.twist.twist.linear.x = ovx
                    od.twist.twist.angular.z = owz
                    ros_node.odom_pubs[rid].publish(od)

                    t = TransformStamped()
                    t.header.stamp = stamp
                    t.header.frame_id = odom_frame
                    t.child_frame_id = base_frame
                    t.transform.translation.x = ox
                    t.transform.translation.y = oy
                    t.transform.rotation = od.pose.pose.orientation
                    tf_msg.transforms.append(t)

                if frame % 2 == 0:
                    w_pos, w_ori = art.get_world_poses()
                    p = w_pos.numpy()[0]
                    q = w_ori.numpy()[0]
                    robot_xy_cache.append((float(p[0]), float(p[1])))

                    ps = PoseStamped()
                    ps.header.stamp = stamp
                    ps.header.frame_id = "map"
                    ps.pose.position.x = float(p[0])
                    ps.pose.position.y = float(p[1])
                    ps.pose.position.z = float(p[2])
                    ps.pose.orientation.w = float(q[0])
                    ps.pose.orientation.x = float(q[1])
                    ps.pose.orientation.y = float(q[2])
                    ps.pose.orientation.z = float(q[3])
                    ros_node.gt_pose_pubs[rid].publish(ps)

                    if not args.sensors:
                        ros_node.pose_pubs[rid].publish(ps)
                        od = Odometry()
                        od.header = ps.header
                        od.child_frame_id = f"{rid}/base_footprint"
                        od.pose.pose = ps.pose
                        ros_node.odom_pubs[rid].publish(od)

                        t = TransformStamped()
                        t.header = ps.header
                        t.child_frame_id = f"{rid}/base_footprint"
                        t.transform.translation.x = float(p[0])
                        t.transform.translation.y = float(p[1])
                        t.transform.rotation = ps.pose.orientation
                        tf_msg.transforms.append(t)

            if tf_msg.transforms:
                ros_node.tf_pub.publish(tf_msg)

            # Update AMR LED status bars, Station waiting cargo boxes, & 3D per-robot route lines
            if frame % 4 == 0 and ros_node.fleet_viz:
                starts, ends, lcols, lsizes = [], [], [], []
                gpts, gcols, gsizes = [], [], []
                robots_viz = ros_node.fleet_viz.get("robots", ros_node.fleet_viz) if isinstance(ros_node.fleet_viz, dict) else {}
                stations_viz = ros_node.fleet_viz.get("stations", {}) if isinstance(ros_node.fleet_viz, dict) else {}

                # Update 3D waiting cargo boxes & overhead status beacons on P1/P2/D1/D2 conveyors
                if args.realistic and stations_viz:
                    for nid, sinfo in stations_viz.items():
                        stype = sinfo.get("type", "")
                        base_p = f"/World/Warehouse/Station_{nid}"
                        if stype == "pickup":
                            waiting = int(sinfo.get("waiting", 0))
                            urgent = int(sinfo.get("urgent", 0))
                            for si in range(4):
                                sp = stage.GetPrimAtPath(f"{base_p}/CargoSlot_{si}")
                                if sp.IsValid():
                                    vis = UsdGeom.Tokens.inherited if si < waiting else UsdGeom.Tokens.invisible
                                    UsdGeom.Imageable(sp).GetVisibilityAttr().Set(vis)
                                    if si < waiting:
                                        col = (0.98, 0.24, 0.14) if si < urgent else (0.86, 0.66, 0.36)
                                        UsdGeom.Gprim(sp).CreateDisplayColorAttr([Gf.Vec3f(*col)])
                            bp = stage.GetPrimAtPath(f"{base_p}/StatusBeacon")
                            if bp.IsValid():
                                bcol = (1.0, 0.22, 0.12) if urgent > 0 else ((0.12, 0.78, 1.0) if waiting > 0 else (0.28, 0.32, 0.38))
                                UsdGeom.Gprim(bp).CreateDisplayColorAttr([Gf.Vec3f(*bcol)])
                            if waiting > 0 and debug_draw is not None:
                                sx, sy = float(sinfo["x"]) - 1.15, float(sinfo["y"])
                                pcol = (1.0, 0.25, 0.15, 1.0) if urgent > 0 else (0.15, 0.80, 1.0, 1.0)
                                gpts.append((sx, sy, 2.75))
                                gcols.append(pcol)
                                gsizes.append(22.0)
                        elif stype == "dropoff":
                            delivered = int(sinfo.get("delivered", 0))
                            incoming = int(sinfo.get("incoming", 0))
                            show_n = min(4, delivered)
                            for si in range(4):
                                sp = stage.GetPrimAtPath(f"{base_p}/CargoSlot_{si}")
                                if sp.IsValid():
                                    vis = UsdGeom.Tokens.inherited if si < show_n else UsdGeom.Tokens.invisible
                                    UsdGeom.Imageable(sp).GetVisibilityAttr().Set(vis)
                                    if si < show_n:
                                        UsdGeom.Gprim(sp).CreateDisplayColorAttr([Gf.Vec3f(0.42, 0.78, 0.52)])
                            bp = stage.GetPrimAtPath(f"{base_p}/StatusBeacon")
                            if bp.IsValid():
                                bcol = (0.15, 0.95, 0.45) if incoming > 0 else (0.28, 0.32, 0.38)
                                UsdGeom.Gprim(bp).CreateDisplayColorAttr([Gf.Vec3f(*bcol)])

                for idx, (rid, info) in enumerate(sorted(robots_viz.items())):
                    if not isinstance(info, dict) or "state" not in info:
                        continue
                    st_name = info.get("state", "IDLE")
                    st_rgb = STATE_COLORS.get(st_name, DEFAULT_STATE_COLOR)
                    r_rgb = ROBOT_ACCENT_COLORS[idx % len(ROBOT_ACCENT_COLORS)]

                    # AMR LED light strips show MISSION STATE (Blue=Pickup, Green=Dropoff, Yellow=Charge, Red=Fault)
                    if args.robot == "amr" and last_state_vis.get(rid) != st_name:
                        last_state_vis[rid] = st_name
                        for strip in ("led_strip_L", "led_strip_R", "led_strip_F"):
                            sp = stage.GetPrimAtPath(f"/World/{rid}/base_link/{strip}")
                            if sp.IsValid():
                                UsdGeom.Gprim(sp).CreateDisplayColorAttr([Gf.Vec3f(*st_rgb)])

                    # 3D route lines use ROBOT IDENTITY COLOR + subtle parallel lane offset & z-layer so paths never overlap!
                    pts = info.get("path_xy", [])
                    if len(pts) >= 2 and debug_draw is not None:
                        line_rgba = (r_rgb[0], r_rgb[1], r_rgb[2], 0.95)
                        goal_rgba = (st_rgb[0], st_rgb[1], st_rgb[2], 1.0)
                        z_layer = 0.06 + idx * 0.03
                        lane_off = (idx - (len(robots) - 1) / 2.0) * 0.07
                        for i in range(len(pts) - 1):
                            x1, y1 = pts[i][0], pts[i][1]
                            x2, y2 = pts[i + 1][0], pts[i + 1][1]
                            dx, dy = x2 - x1, y2 - y1
                            seg_len = math.hypot(dx, dy)
                            nx, ny = (-dy / seg_len, dx / seg_len) if seg_len > 1e-4 else (0.0, 0.0)
                            # Keep first point anchored at robot center, offset subsequent waypoints into parallel tracks
                            ox1, oy1 = (0.0, 0.0) if i == 0 else (nx * lane_off, ny * lane_off)
                            ox2, oy2 = nx * lane_off, ny * lane_off
                            starts.append((x1 + ox1, y1 + oy1, z_layer))
                            ends.append((x2 + ox2, y2 + oy2, z_layer))
                            lcols.append(line_rgba)
                            lsizes.append(4.5)
                        gpts.append((pts[-1][0] + nx * lane_off, pts[-1][1] + ny * lane_off, z_layer + 0.06))
                        gcols.append(goal_rgba)
                        gsizes.append(16.0)

                if debug_draw is not None:
                    debug_draw.clear_lines()
                    debug_draw.clear_points()
                    if starts:
                        debug_draw.draw_lines(starts, ends, lcols, lsizes)
                    if gpts:
                        debug_draw.draw_points(gpts, gcols, gsizes)

            # Patrol dynamic worker obstacle slowly (0.40 m/s) AND yield if any robot is close!
            if dyn_prim is not None and dyn_prim.IsValid():
                worker_blocked = False
                for rx, ry in robot_xy_cache:
                    d_r = math.hypot(rx - 10.0, ry - worker_y)
                    ahead = (ry - worker_y) * worker_dir > -0.25
                    if d_r < 1.35 or (ahead and d_r < 1.75 and abs(rx - 10.0) < 1.25):
                        worker_blocked = True
                        break
                if not worker_blocked and step_dt > 0.0:
                    worker_y += worker_dir * worker_speed * step_dt
                    if worker_y >= 10.4:
                        worker_y = 10.4
                        worker_dir = -1.0
                    elif worker_y <= 3.6:
                        worker_y = 3.6
                        worker_dir = 1.0

                xf = UsdGeom.Xformable(dyn_prim)
                for op in xf.GetOrderedXformOps():
                    if op.GetOpType() == UsdGeom.XformOp.TypeTranslate:
                        op.Set(Gf.Vec3d(10.0, worker_y, 0.0 if args.realistic else 0.55))
                        break
                if frame % 2 == 0:
                    dp = PoseStamped()
                    dp.header.stamp = stamp
                    dp.header.frame_id = "map"
                    dp.pose.position.x = 10.0
                    dp.pose.position.y = float(worker_y)
                    dp.pose.orientation.w = 1.0
                    ros_node.dyn_pub.publish(dp)

            frame += 1
            if args.max_steps > 0 and frame >= args.max_steps:
                break
    finally:
        ros_node.destroy_node()
        rclpy.shutdown()
        app_utils.stop()
        simulation_app.close()


if __name__ == "__main__":
    main()
