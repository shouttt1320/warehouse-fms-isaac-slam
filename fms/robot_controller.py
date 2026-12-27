"""Simple Differential-Drive Waypoint Controller (shared by 2D Sim & Isaac Sim)."""

from __future__ import annotations

import math


def wrap_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def compute_go_to_goal(
    x: float,
    y: float,
    yaw: float,
    gx: float,
    gy: float,
    max_linear: float = 0.65,
    max_angular: float = 0.95,
    goal_tol: float = 0.28,
    kp_ang: float = 1.2,
    yaw_deadband_deg: float = 2.5,
    turn_in_place_deg: float = 52.0,
) -> tuple[float, float, bool]:
    """Compute (linear_vel, angular_vel, reached) to drive smoothly toward (gx, gy).

    Tuned for PhysX 18kg Industrial Lift AMR + 15 Hz control + AMCL localization:
      - Moderate kp_ang (1.2) & max_angular (0.95 rad/s) prevent inertial zig-zag overshoot.
      - 2.5 deg deadband removes micro-wobble along straight narrow aisles.
      - 52 deg turn-in-place threshold & 0.28m goal_tol prevent stop-and-spin stutter near nodes.
    """
    dx = gx - x
    dy = gy - y
    dist = math.hypot(dx, dy)
    if dist <= goal_tol:
        return 0.0, 0.0, True

    desired_yaw = math.atan2(dy, dx)
    yaw_err = wrap_angle(desired_yaw - yaw)

    if abs(yaw_err) < math.radians(yaw_deadband_deg):
        ang_vel = 0.0
    else:
        ang_vel = max(-max_angular, min(max_angular, kp_ang * yaw_err))

    if abs(yaw_err) > math.radians(turn_in_place_deg):
        lin_vel = 0.0
    else:
        speed_scale = max(0.20, math.cos(yaw_err) ** 2)
        lin_vel = min(max_linear, max(0.14, dist * 0.95)) * speed_scale

    return lin_vel, ang_vel, False
