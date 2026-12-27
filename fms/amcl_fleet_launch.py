"""ROS 2 Launch file for Multi-Robot AMCL Localization over a shared SLAM Warehouse Map.

Launches:
  - 1x nav2_map_server serving maps/warehouse_realistic.yaml on /map
  - Nx nav2_amcl nodes (amcl_robot_1 .. amcl_robot_N), each subscribing to
    /{rid}/scan and TF ({rid}/odom -> {rid}/base_footprint), initialized at
    its exact warehouse spawn pose, and publishing /{rid}/amcl_pose + map->{rid}/odom TF.
  - 1x nav2_lifecycle_manager auto-activating all localization nodes.

Usage:
  ros2 launch /home/jw/Documents/PersonalProjects/WarehouseFMS/fms/amcl_fleet_launch.py \
      robots:=4 \
      map:=/home/jw/Documents/PersonalProjects/WarehouseFMS/maps/warehouse_realistic.yaml \
      config:=/home/jw/Documents/PersonalProjects/WarehouseFMS/config/warehouse_realistic.yaml
"""

from __future__ import annotations

import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _build_nodes(context, *args, **kwargs):
    num_robots = int(LaunchConfiguration("robots").perform(context))
    map_yaml = LaunchConfiguration("map").perform(context)
    cfg_yaml = LaunchConfiguration("config").perform(context)

    with open(cfg_yaml, "r", encoding="utf-8") as f:
        cfg = yaml.safe_load(f)

    nodes_map = cfg["nodes"]
    spawns = cfg["spawns"][:num_robots]

    actions = [
        Node(
            package="nav2_map_server",
            executable="map_server",
            name="map_server",
            output="screen",
            parameters=[
                {
                    "use_sim_time": True,
                    "yaml_filename": map_yaml,
                }
            ],
        )
    ]

    lifecycle_names = ["map_server"]

    for sp in spawns:
        rid = sp["id"]
        n = nodes_map[sp["node"]]
        sx, sy = float(n["x"]), float(n["y"])
        node_name = f"amcl_{rid}"
        lifecycle_names.append(node_name)

        actions.append(
            Node(
                package="nav2_amcl",
                executable="amcl",
                name=node_name,
                output="screen",
                parameters=[
                    {
                        "use_sim_time": True,
                        "global_frame_id": "map",
                        "odom_frame_id": f"{rid}/odom",
                        "base_frame_id": f"{rid}/base_footprint",
                        "scan_topic": f"/{rid}/scan",
                        "map_topic": "/map",
                        "robot_model_type": "nav2_amcl::DifferentialMotionModel",
                        "set_initial_pose": True,
                        "initial_pose": {"x": sx, "y": sy, "z": 0.0, "yaw": 0.0},
                        "always_reset_initial_pose": False,
                        "laser_model_type": "likelihood_field",
                        "laser_max_range": 10.0,
                        "laser_min_range": 0.52,
                        "max_beams": 90,
                        "min_particles": 300,
                        "max_particles": 1200,
                        "update_min_d": 0.04,
                        "update_min_a": 0.05,
                        "alpha1": 0.12,
                        "alpha2": 0.12,
                        "alpha3": 0.12,
                        "alpha4": 0.12,
                        "z_hit": 0.75,
                        "z_rand": 0.25,
                        "sigma_hit": 0.18,
                        "resample_interval": 1,
                        "transform_tolerance": 0.5,
                        "tf_broadcast": True,
                    }
                ],
                remappings=[
                    ("amcl_pose", f"/{rid}/amcl_pose"),
                    ("particle_cloud", f"/{rid}/particle_cloud"),
                    ("initialpose", f"/{rid}/initialpose"),
                ],
            )
        )

    actions.append(
        Node(
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            name="lifecycle_manager_localization",
            output="screen",
            parameters=[
                {
                    "use_sim_time": True,
                    "autostart": True,
                    "bond_timeout": 0.0,
                    "node_names": lifecycle_names,
                }
            ],
        )
    )
    return actions


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        [
            DeclareLaunchArgument("robots", default_value="3"),
            DeclareLaunchArgument(
                "map",
                default_value="/home/jw/Documents/PersonalProjects/WarehouseFMS/maps/warehouse_realistic.yaml",
            ),
            DeclareLaunchArgument(
                "config",
                default_value="/home/jw/Documents/PersonalProjects/WarehouseFMS/config/warehouse_realistic.yaml",
            ),
            OpaqueFunction(function=_build_nodes),
        ]
    )
