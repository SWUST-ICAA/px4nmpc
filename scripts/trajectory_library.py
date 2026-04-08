#!/usr/bin/env python3

import math
from typing import Callable, Tuple

import numpy as np


Array3 = np.ndarray
TrajectorySample = Tuple[Array3, Array3, Array3]


def _omega_from_speed(radius: float, speed: float) -> float:
    return float(speed) / max(float(radius), 1e-6)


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
    radius: float,
    speed: float,
    center: Array3,
    z_ned: float,
) -> TrajectorySample:
    omega = _omega_from_speed(radius, speed)
    x = center[0] + radius * math.sin(omega * t)
    y = center[1] + 0.5 * radius * math.sin(2.0 * omega * t)
    z = z_ned
    vx = radius * omega * math.cos(omega * t)
    vy = radius * omega * math.cos(2.0 * omega * t)
    vz = 0.0
    ax = -radius * omega * omega * math.sin(omega * t)
    ay = -2.0 * radius * omega * omega * math.sin(2.0 * omega * t)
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
    radius: float,
    speed: float,
    center: Array3,
    tilt_angle_rad: float,
) -> TrajectorySample:
    omega = _omega_from_speed(radius, speed)
    position_local = np.array(
        [radius * math.sin(omega * t), 0.5 * radius * math.sin(2.0 * omega * t), 0.0],
        dtype=float,
    )
    velocity_local = np.array(
        [radius * omega * math.cos(omega * t), radius * omega * math.cos(2.0 * omega * t), 0.0],
        dtype=float,
    )
    acceleration_local = np.array(
        [
            -radius * omega * omega * math.sin(omega * t),
            -2.0 * radius * omega * omega * math.sin(2.0 * omega * t),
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
        radius=1.5,
        speed=1.0,
        center=center,
        tilt_angle_rad=0.35,
    )
    print("tilted_figure_eight_ned z:", tilted_sample[0][2])
