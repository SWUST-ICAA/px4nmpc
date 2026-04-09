#!/usr/bin/env python3

import math
from typing import Callable, Tuple

import numpy as np


Array3 = np.ndarray
TrajectorySample = Tuple[Array3, Array3, Array3]
PathTimeProfile = Tuple[float, float, float]


def _omega_from_speed(radius: float, speed: float) -> float:
    return float(speed) / max(float(radius), 1e-6)


def _omega_from_period(period_s: float) -> float:
    return 2.0 * math.pi / max(float(period_s), 1e-6)


def ramped_path_profile(elapsed_s: float, speed_ramp_time_s: float) -> PathTimeProfile:
    elapsed = max(float(elapsed_s), 0.0)
    ramp = float(speed_ramp_time_s)

    if ramp <= 0.0:
        return elapsed, 1.0, 0.0

    if elapsed >= ramp:
        return elapsed - 0.5 * ramp, 1.0, 0.0

    u = elapsed / ramp
    path_time_s = ramp * (u ** 3 - 0.5 * u ** 4)
    path_time_rate = 3.0 * u * u - 2.0 * u * u * u
    path_time_accel = (6.0 * u - 6.0 * u * u) / ramp
    return path_time_s, path_time_rate, path_time_accel


def apply_time_reparameterization(
    velocity_path: Array3,
    acceleration_path: Array3,
    path_time_rate: float,
    path_time_accel: float,
) -> Tuple[Array3, Array3]:
    velocity_path = np.asarray(velocity_path, dtype=float)
    acceleration_path = np.asarray(acceleration_path, dtype=float)
    velocity = velocity_path * float(path_time_rate)
    acceleration = (
        acceleration_path * float(path_time_rate) * float(path_time_rate)
        + velocity_path * float(path_time_accel)
    )
    return velocity, acceleration


def _rotation_x(angle_rad: float) -> np.ndarray:
    c = math.cos(angle_rad)
    s = math.sin(angle_rad)
    return np.array(
        [
            [1.0, 0.0, 0.0],
            [0.0, c, -s],
            [0.0, s, c],
        ],
        dtype=float,
    )


def _apply_tilt(
    position_local: Array3,
    velocity_local: Array3,
    acceleration_local: Array3,
    center: Array3,
    tilt_angle_rad: float,
) -> TrajectorySample:
    rotation = _rotation_x(tilt_angle_rad)
    position = center + rotation @ position_local
    velocity = rotation @ velocity_local
    acceleration = rotation @ acceleration_local
    return position, velocity, acceleration


def circle_ned(
    t: float,
    radius: float,
    speed: float,
    center: Array3,
    z_ned: float,
) -> TrajectorySample:
    omega = _omega_from_speed(radius, speed)
    x = center[0] + radius * math.cos(omega * t)
    y = center[1] + radius * math.sin(omega * t)
    z = z_ned
    vx = -radius * omega * math.sin(omega * t)
    vy = radius * omega * math.cos(omega * t)
    vz = 0.0
    ax = -radius * omega * omega * math.cos(omega * t)
    ay = -radius * omega * omega * math.sin(omega * t)
    az = 0.0
    return (
        np.array([x, y, z], dtype=float),
        np.array([vx, vy, vz], dtype=float),
        np.array([ax, ay, az], dtype=float),
    )


def figure_eight_ned(
    t: float,
    x_amplitude: float,
    y_amplitude: float,
    period_s: float,
    center: Array3,
    z_ned: float,
) -> TrajectorySample:
    omega = _omega_from_period(period_s)
    x = center[0] + x_amplitude * math.sin(omega * t)
    y = center[1] + y_amplitude * math.sin(2.0 * omega * t)
    z = z_ned
    vx = x_amplitude * omega * math.cos(omega * t)
    vy = 2.0 * y_amplitude * omega * math.cos(2.0 * omega * t)
    vz = 0.0
    ax = -x_amplitude * omega * omega * math.sin(omega * t)
    ay = -4.0 * y_amplitude * omega * omega * math.sin(2.0 * omega * t)
    az = 0.0
    return (
        np.array([x, y, z], dtype=float),
        np.array([vx, vy, vz], dtype=float),
        np.array([ax, ay, az], dtype=float),
    )


def tilted_circle_ned(
    t: float,
    radius: float,
    speed: float,
    center: Array3,
    tilt_angle_rad: float,
) -> TrajectorySample:
    omega = _omega_from_speed(radius, speed)
    position_local = np.array(
        [radius * math.cos(omega * t), radius * math.sin(omega * t), 0.0], dtype=float
    )
    velocity_local = np.array(
        [-radius * omega * math.sin(omega * t), radius * omega * math.cos(omega * t), 0.0],
        dtype=float,
    )
    acceleration_local = np.array(
        [
            -radius * omega * omega * math.cos(omega * t),
            -radius * omega * omega * math.sin(omega * t),
            0.0,
        ],
        dtype=float,
    )
    return _apply_tilt(
        position_local,
        velocity_local,
        acceleration_local,
        center,
        tilt_angle_rad,
    )


def tilted_figure_eight_ned(
    t: float,
    x_amplitude: float,
    y_amplitude: float,
    period_s: float,
    center: Array3,
    tilt_angle_rad: float,
) -> TrajectorySample:
    omega = _omega_from_period(period_s)
    position_local = np.array(
        [x_amplitude * math.sin(omega * t), y_amplitude * math.sin(2.0 * omega * t), 0.0],
        dtype=float,
    )
    velocity_local = np.array(
        [
            x_amplitude * omega * math.cos(omega * t),
            2.0 * y_amplitude * omega * math.cos(2.0 * omega * t),
            0.0,
        ],
        dtype=float,
    )
    acceleration_local = np.array(
        [
            -x_amplitude * omega * omega * math.sin(omega * t),
            -4.0 * y_amplitude * omega * omega * math.sin(2.0 * omega * t),
            0.0,
        ],
        dtype=float,
    )
    return _apply_tilt(
        position_local,
        velocity_local,
        acceleration_local,
        center,
        tilt_angle_rad,
    )


def get_trajectory_generator(name: str) -> Callable[..., TrajectorySample]:
    generators = {
        "circle": circle_ned,
        "figure_eight": figure_eight_ned,
        "tilted_circle": tilted_circle_ned,
        "tilted_figure_eight": tilted_figure_eight_ned,
    }
    if name not in generators:
        raise ValueError(f"Unsupported trajectory type: {name}")
    return generators[name]


if __name__ == "__main__":
    center = np.array([0.0, 0.0, -1.5], dtype=float)
    sample = circle_ned(0.5, radius=1.5, speed=1.0, center=center, z_ned=-1.5)
    print("circle_ned shapes:", [value.shape for value in sample])
    tilted_sample = tilted_figure_eight_ned(
        0.5,
        x_amplitude=1.5,
        y_amplitude=0.75,
        period_s=4.0,
        center=center,
        tilt_angle_rad=0.35,
    )
    print("tilted_figure_eight_ned z:", tilted_sample[0][2])
