"""Multi-Robot Namespaced Nav2 Stack Launcher (Planner + DWB Local Controller + Costmaps).

Designed to sit directly underneath our VDA 5050 MQTT Robot Agent:
  - Central FMS (fms_server.py) handles global MRTA/MAPF and sends VDA 5050 Base nodes over MQTT
  - On-Robot VDA 5050 Agent (vda5050_robot_agent.py) forwards each released Base node to
    /{rid}/navigate_to_pose (Nav2 Action)
  - This launch file starts an isolated Nav2 stack per requested robot (e.g. robot_1 or all):
      * controller_server (DWBLocalPlanner + RTX LiDAR local_costmap)
      * planner_server    (NavfnPlanner + shared /map + LiDAR global_costmap)
      * behavior_server   (spin / backup / wait recovery behaviors)
      * bt_navigator      (NavigateToPose Action server)
      * lifecycle_manager_navigation (autostart per robot namespace)

Usage:
  ros2 launch /home/jw/Documents/PersonalProjects/WarehouseFMS/fms/nav2_fleet_launch.py \
      nav2_robots:=robot_1
"""

from __future__ import annotations

import os
import yaml

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _make_robot_nav2_nodes(rid: str) -> list[Node]:
    base_frame = f"{rid}/base_footprint"
    odom_frame = f"{rid}/odom"
    scan_topic = f"/{rid}/scan"
    odom_topic = f"/{rid}/odom"
    cmd_topic = f"/{rid}/cmd_vel"

    controller_params = {
        "use_sim_time": True,
        "controller_frequency": 15.0,
        "min_x_velocity_threshold": 0.001,
        "min_y_velocity_threshold": 0.5,
        "min_theta_velocity_threshold": 0.001,
        "failure_tolerance": 0.3,
        "progress_checker_plugins": ["progress_checker"],
        "goal_checker_plugins": ["general_goal_checker"],
        "controller_plugins": ["FollowPath"],
        "odom_topic": odom_topic,
        "progress_checker": {
            "plugin": "nav2_controller::SimpleProgressChecker",
            "required_movement_radius": 0.12,
            "movement_time_allowance": 8.0,
        },
        "general_goal_checker": {
            "stateful": True,
            "plugin": "nav2_controller::SimpleGoalChecker",
            "xy_goal_tolerance": 0.28,
            "yaw_goal_tolerance": 3.14,
        },
        "FollowPath": {
            "plugin": "dwb_core::DWBLocalPlanner",
            "debug_trajectory_details": False,
            "min_vel_x": 0.0,
            "min_vel_y": 0.0,
            "max_vel_x": 0.55,
            "max_vel_y": 0.0,
            "max_vel_theta": 1.0,
            "min_speed_xy": 0.0,
            "max_speed_xy": 0.55,
            "min_speed_theta": 0.0,
            "acc_lim_x": 1.2,
            "acc_lim_y": 0.0,
            "acc_lim_theta": 2.0,
            "decel_lim_x": -1.5,
            "decel_lim_y": 0.0,
            "decel_lim_theta": -2.2,
            "vx_samples": 16,
            "vy_samples": 1,
            "vtheta_samples": 20,
            "sim_time": 1.4,
            "linear_granularity": 0.05,
            "angular_granularity": 0.025,
            "transform_tolerance": 0.4,
            "xy_goal_tolerance": 0.28,
            "trans_stopped_velocity": 0.15,
            "short_circuit_trajectory_evaluation": True,
            "stateful": True,
            "critics": [
                "RotateToGoal",
                "Oscillation",
                "BaseObstacle",
                "GoalAlign",
                "PathAlign",
                "PathDist",
                "GoalDist",
            ],
            "BaseObstacle.scale": 0.15,
            "PathAlign.scale": 28.0,
            "PathAlign.forward_point_distance": 0.25,
            "GoalAlign.scale": 18.0,
            "GoalAlign.forward_point_distance": 0.25,
            "PathDist.scale": 32.0,
            "GoalDist.scale": 24.0,
            "RotateToGoal.scale": 12.0,
            "RotateToGoal.slowing_factor": 4.0,
            "RotateToGoal.lookahead_time": -1.0,
        },
    }

    local_costmap_params = {
        "local_costmap": {
            "ros__parameters": {
                "use_sim_time": True,
                "update_frequency": 6.0,
                "publish_frequency": 3.0,
                "global_frame": odom_frame,
                "robot_base_frame": base_frame,
                "rolling_window": True,
                "width": 5,
                "height": 5,
                "resolution": 0.05,
                "robot_radius": 0.32,
                "plugins": ["obstacle_layer", "inflation_layer"],
                "obstacle_layer": {
                    "plugin": "nav2_costmap_2d::ObstacleLayer",
                    "enabled": True,
                    "observation_sources": "scan",
                    "scan": {
                        "topic": scan_topic,
                        "max_obstacle_height": 2.0,
                        "clearing": True,
                        "marking": True,
                        "data_type": "LaserScan",
                        "raytrace_max_range": 7.0,
                        "raytrace_min_range": 0.52,
                        "obstacle_max_range": 6.0,
                        "obstacle_min_range": 0.52,
                    },
                },
                "inflation_layer": {
                    "plugin": "nav2_costmap_2d::InflationLayer",
                    "cost_scaling_factor": 5.0,
                    "inflation_radius": 0.42,
                },
                "always_send_full_costmap": True,
            }
        }
    }

    planner_params = {
        "use_sim_time": True,
        "expected_planner_frequency": 5.0,
        "planner_plugins": ["GridBased"],
        "GridBased": {
            "plugin": "nav2_navfn_planner::NavfnPlanner",
            "tolerance": 0.35,
            "use_astar": True,
            "allow_unknown": True,
        },
    }

    global_costmap_params = {
        "global_costmap": {
            "ros__parameters": {
                "use_sim_time": True,
                "update_frequency": 2.0,
                "publish_frequency": 1.0,
                "global_frame": "map",
                "robot_base_frame": base_frame,
                "robot_radius": 0.32,
                "resolution": 0.05,
                "track_unknown_space": True,
                "plugins": ["static_layer", "obstacle_layer", "inflation_layer"],
                "static_layer": {
                    "plugin": "nav2_costmap_2d::StaticLayer",
                    "map_subscribe_transient_local": True,
                    "map_topic": "/map",
                },
                "obstacle_layer": {
                    "plugin": "nav2_costmap_2d::ObstacleLayer",
                    "enabled": True,
                    "observation_sources": "scan",
                    "scan": {
                        "topic": scan_topic,
                        "max_obstacle_height": 2.0,
                        "clearing": True,
                        "marking": True,
                        "data_type": "LaserScan",
                        "raytrace_max_range": 7.0,
                        "raytrace_min_range": 0.52,
                        "obstacle_max_range": 6.0,
                        "obstacle_min_range": 0.52,
                    },
                },
                "inflation_layer": {
                    "plugin": "nav2_costmap_2d::InflationLayer",
                    "cost_scaling_factor": 5.0,
                    "inflation_radius": 0.42,
                },
                "always_send_full_costmap": True,
            }
        }
    }

    behavior_params = {
        "use_sim_time": True,
        "local_costmap_topic": "local_costmap/costmap_raw",
        "global_costmap_topic": "global_costmap/costmap_raw",
        "local_footprint_topic": "local_costmap/published_footprint",
        "global_footprint_topic": "global_costmap/published_footprint",
        "cycle_frequency": 10.0,
        "behavior_plugins": ["spin", "backup", "wait"],
        "spin": {"plugin": "nav2_behaviors::Spin"},
        "backup": {"plugin": "nav2_behaviors::BackUp"},
        "wait": {"plugin": "nav2_behaviors::Wait"},
        "local_frame": odom_frame,
        "global_frame": "map",
        "robot_base_frame": base_frame,
        "transform_tolerance": 0.4,
        "simulate_ahead_time": 1.5,
        "max_rotational_vel": 0.9,
        "min_rotational_vel": 0.25,
        "rotational_acc_lim": 1.8,
    }

    bt_params = {
        "use_sim_time": True,
        "global_frame": "map",
        "robot_base_frame": base_frame,
        "odom_topic": odom_topic,
        "bt_loop_duration": 20,
        "default_server_timeout": 20,
        "wait_for_service_timeout": 1000,
    }

    # Write a per-robot YAML parameter file with exact FQNs so Nav2's nested
    # local_costmap/global_costmap sub-nodes receive robot_base_frame & scan topic.
    full_yaml = {
        f"/{rid}/controller_server": {"ros__parameters": controller_params},
        f"/{rid}/local_costmap/local_costmap": local_costmap_params["local_costmap"],
        f"/{rid}/planner_server": {"ros__parameters": planner_params},
        f"/{rid}/global_costmap/global_costmap": global_costmap_params["global_costmap"],
        f"/{rid}/behavior_server": {"ros__parameters": behavior_params},
        f"/{rid}/bt_navigator": {"ros__parameters": bt_params},
    }
    yaml_path = f"/tmp/nav2_warehouse_{rid}.yaml"
    with open(yaml_path, "w", encoding="utf-8") as f:
        yaml.safe_dump(full_yaml, f, sort_keys=False)

    remaps = [
        ("/tf", "/tf"),
        ("/tf_static", "/tf_static"),
        ("cmd_vel", cmd_topic),
        ("odom", odom_topic),
        ("map", "/map"),
    ]

    return [
        Node(
            package="nav2_controller",
            executable="controller_server",
            name="controller_server",
            namespace=rid,
            output="screen",
            parameters=[yaml_path],
            remappings=remaps,
        ),
        Node(
            package="nav2_planner",
            executable="planner_server",
            name="planner_server",
            namespace=rid,
            output="screen",
            parameters=[yaml_path],
            remappings=remaps,
        ),
        Node(
            package="nav2_behaviors",
            executable="behavior_server",
            name="behavior_server",
            namespace=rid,
            output="screen",
            parameters=[yaml_path],
            remappings=remaps,
        ),
        Node(
            package="nav2_bt_navigator",
            executable="bt_navigator",
            name="bt_navigator",
            namespace=rid,
            output="screen",
            parameters=[yaml_path],
            remappings=remaps,
        ),
        Node(
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            name="lifecycle_manager_navigation",
            namespace=rid,
            output="screen",
            parameters=[
                {
                    "use_sim_time": True,
                    "autostart": True,
                    "bond_timeout": 0.0,
                    "node_names": [
                        "controller_server",
                        "planner_server",
                        "behavior_server",
                        "bt_navigator",
                    ],
                }
            ],
        ),
    ]


def _build_nodes(context, *args, **kwargs):
    raw = LaunchConfiguration("nav2_robots").perform(context).strip()
    if not raw:
        return []
    rids = [r.strip() for r in raw.split(",") if r.strip()]
    actions = []
    for rid in rids:
        actions.extend(_make_robot_nav2_nodes(rid))
    return actions


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "nav2_robots",
                default_value="robot_1",
                description="Comma-separated robot IDs to launch Nav2 for (e.g. 'robot_1' or 'robot_1,robot_2,robot_3')",
            ),
            OpaqueFunction(function=_build_nodes),
        ]
    )
