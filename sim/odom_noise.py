"""Wheel odometry integrator with configurable noise & systematic drift.

Used by the Isaac Sim ROS 2 bridge so SLAM parameter experiments can test
realistic odometry drift (wheel slip, scale error, angular bias) while
comparing against exact simulator ground truth (/gt_pose).
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class OdomNoiseConfig:
    """Noise and systematic drift parameters for differential-drive wheel odometry."""

    linear_std_per_m: float = 0.0      # Random translation error std [m / sqrt(m)]
    angular_std_per_rad: float = 0.0   # Random yaw error std [rad / sqrt(rad)]
    angular_from_linear_std: float = 0.0  # Yaw drift per meter driven [rad / m]
    linear_scale_bias: float = 1.0     # Systematic wheel radius / slip scale factor
    angular_scale_bias: float = 1.0    # Systematic wheel-base / turn bias factor


NOISE_PRESETS: dict[str, OdomNoiseConfig] = {
    "off": OdomNoiseConfig(),
    "low": OdomNoiseConfig(
        linear_std_per_m=0.015,
        angular_std_per_rad=0.025,
        angular_from_linear_std=0.008,
        linear_scale_bias=1.01,
        angular_scale_bias=0.985,
    ),
    "high": OdomNoiseConfig(
        linear_std_per_m=0.045,
        angular_std_per_rad=0.08,
        angular_from_linear_std=0.025,
        linear_scale_bias=1.04,
        angular_scale_bias=0.94,
    ),
}


class WheelOdometryEstimator:
    """Integrates left/right wheel angles into 2D odometry (x, y, yaw, vx, wz)."""

    def __init__(
        self,
        wheel_radius: float = 0.033,
        wheel_base: float = 0.288,
        noise_preset: str = "low",
        seed: int = 42,
    ) -> None:
        if noise_preset not in NOISE_PRESETS:
            raise ValueError(f"Unknown noise preset '{noise_preset}'. Choose from {list(NOISE_PRESETS)}")

        self.wheel_radius = wheel_radius
        self.wheel_base = wheel_base
        self.noise = NOISE_PRESETS[noise_preset]
        self.rng = np.random.default_rng(seed)

        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.vx = 0.0
        self.wz = 0.0

        self._prev_left: float | None = None
        self._prev_right: float | None = None

    def reset(self, x: float = 0.0, y: float = 0.0, yaw: float = 0.0) -> None:
        self.x = x
        self.y = y
        self.yaw = yaw
        self.vx = 0.0
        self.wz = 0.0
        self._prev_left = None
        self._prev_right = None

    def update(self, left_angle: float, right_angle: float, dt: float) -> tuple[float, float, float, float, float]:
        """Update pose from wheel joint angles [rad] and timestep dt [s]."""
        if self._prev_left is None or self._prev_right is None or dt <= 1e-6:
            self._prev_left = left_angle
            self._prev_right = right_angle
            return self.x, self.y, self.yaw, 0.0, 0.0

        # Unwrap wheel joint angles (Isaac Sim wraps continuous DOF positions to [-pi, pi])
        d_left_rad = math.atan2(
            math.sin(left_angle - self._prev_left),
            math.cos(left_angle - self._prev_left),
        )
        d_right_rad = math.atan2(
            math.sin(right_angle - self._prev_right),
            math.cos(right_angle - self._prev_right),
        )
        d_left = d_left_rad * self.wheel_radius
        d_right = d_right_rad * self.wheel_radius
        self._prev_left = left_angle
        self._prev_right = right_angle

        ds_raw = 0.5 * (d_left + d_right)
        dtheta_raw = (d_right - d_left) / self.wheel_base

        # Apply systematic scale bias + zero-mean motion-proportional Gaussian noise
        ds = ds_raw * self.noise.linear_scale_bias
        dtheta = dtheta_raw * self.noise.angular_scale_bias

        abs_ds = abs(ds_raw)
        abs_dtheta = abs(dtheta_raw)

        if abs_ds > 1e-7 and self.noise.linear_std_per_m > 0.0:
            ds += float(self.rng.normal(0.0, self.noise.linear_std_per_m * math.sqrt(abs_ds)))
        if abs_dtheta > 1e-7 and self.noise.angular_std_per_rad > 0.0:
            dtheta += float(self.rng.normal(0.0, self.noise.angular_std_per_rad * math.sqrt(abs_dtheta)))
        if abs_ds > 1e-7 and self.noise.angular_from_linear_std > 0.0:
            dtheta += float(self.rng.normal(0.0, self.noise.angular_from_linear_std * abs_ds))

        # Midpoint Runge-Kutta integration
        mid_yaw = self.yaw + 0.5 * dtheta
        self.x += ds * math.cos(mid_yaw)
        self.y += ds * math.sin(mid_yaw)
        self.yaw = math.atan2(math.sin(self.yaw + dtheta), math.cos(self.yaw + dtheta))

        self.vx = ds / dt
        self.wz = dtheta / dt
        return self.x, self.y, self.yaw, self.vx, self.wz

    @staticmethod
    def yaw_to_quaternion(yaw: float) -> tuple[float, float, float, float]:
        """Convert 2D yaw [rad] into ROS (x, y, z, w) quaternion."""
        half = 0.5 * yaw
        return (0.0, 0.0, math.sin(half), math.cos(half))
