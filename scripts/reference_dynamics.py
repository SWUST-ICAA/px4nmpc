#!/usr/bin/env python3

import math
from typing import Iterable

import numpy as np


def _normalize(vector: np.ndarray, fallback: np.ndarray) -> np.ndarray:
    norm = np.linalg.norm(vector)
    if norm < 1e-9:
        return fallback.copy()
    return vector / norm


def quaternion_normalize(q_wxyz: np.ndarray) -> np.ndarray:
    return _normalize(
        np.asarray(q_wxyz, dtype=float),
        np.array([1.0, 0.0, 0.0, 0.0], dtype=float),
    )


def align_quaternion_sign(q_wxyz: np.ndarray, anchor_q_wxyz: np.ndarray) -> np.ndarray:
    q = quaternion_normalize(q_wxyz)
    anchor_q = quaternion_normalize(anchor_q_wxyz)
    if float(np.dot(q, anchor_q)) < 0.0:
        q = -q
    return q


def quaternion_conjugate(q_wxyz: np.ndarray) -> np.ndarray:
    q = quaternion_normalize(q_wxyz)
    return np.array([q[0], -q[1], -q[2], -q[3]], dtype=float)


def quaternion_multiply(q1_wxyz: np.ndarray, q2_wxyz: np.ndarray) -> np.ndarray:
    w1, x1, y1, z1 = quaternion_normalize(q1_wxyz)
    w2, x2, y2, z2 = quaternion_normalize(q2_wxyz)
    return np.array(
        [
            w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
            w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
            w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
            w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
        ],
        dtype=float,
    )


def quaternion_from_rotation_matrix(rotation: np.ndarray) -> np.ndarray:
    r = np.asarray(rotation, dtype=float)
    trace = np.trace(r)
    if trace > 0.0:
        s = math.sqrt(trace + 1.0) * 2.0
        return quaternion_normalize(
            np.array(
                [
                    0.25 * s,
                    (r[2, 1] - r[1, 2]) / s,
                    (r[0, 2] - r[2, 0]) / s,
                    (r[1, 0] - r[0, 1]) / s,
                ],
                dtype=float,
            )
        )

    diag = np.diag(r)
    index = int(np.argmax(diag))
    if index == 0:
        s = math.sqrt(1.0 + r[0, 0] - r[1, 1] - r[2, 2]) * 2.0
        q = np.array(
            [
                (r[2, 1] - r[1, 2]) / s,
                0.25 * s,
                (r[0, 1] + r[1, 0]) / s,
                (r[0, 2] + r[2, 0]) / s,
            ],
            dtype=float,
        )
    elif index == 1:
        s = math.sqrt(1.0 + r[1, 1] - r[0, 0] - r[2, 2]) * 2.0
        q = np.array(
            [
                (r[0, 2] - r[2, 0]) / s,
                (r[0, 1] + r[1, 0]) / s,
                0.25 * s,
                (r[1, 2] + r[2, 1]) / s,
            ],
            dtype=float,
        )
    else:
        s = math.sqrt(1.0 + r[2, 2] - r[0, 0] - r[1, 1]) * 2.0
        q = np.array(
            [
                (r[1, 0] - r[0, 1]) / s,
                (r[0, 2] + r[2, 0]) / s,
                (r[1, 2] + r[2, 1]) / s,
                0.25 * s,
            ],
            dtype=float,
        )
    return quaternion_normalize(q)


def quaternion_from_accel_and_yaw_ned(
    acceleration_ned: np.ndarray,
    yaw: float,
    gravity: float,
) -> np.ndarray:
    gravity_ned = np.array([0.0, 0.0, gravity], dtype=float)
    z_body = _normalize(gravity_ned - np.asarray(acceleration_ned, dtype=float), gravity_ned)
    x_c = np.array([math.cos(yaw), math.sin(yaw), 0.0], dtype=float)
    y_body = np.cross(z_body, x_c)
    if np.linalg.norm(y_body) < 1e-9:
        y_body = np.array([-math.sin(yaw), math.cos(yaw), 0.0], dtype=float)
    y_body = _normalize(y_body, np.array([0.0, 1.0, 0.0], dtype=float))
    x_body = _normalize(np.cross(y_body, z_body), np.array([1.0, 0.0, 0.0], dtype=float))
    rotation = np.column_stack((x_body, y_body, z_body))
    return quaternion_from_rotation_matrix(rotation)


def yaw_from_velocity_ned(velocity_ned: np.ndarray, fallback_yaw: float = 0.0) -> float:
    velocity = np.asarray(velocity_ned, dtype=float)
    horizontal_speed = np.linalg.norm(velocity[:2])
    if horizontal_speed < 1e-6:
        return float(fallback_yaw)
    return math.atan2(velocity[1], velocity[0])


def yaw_from_quaternion_wxyz(q_wxyz: np.ndarray, fallback_yaw: float = 0.0) -> float:
    q = quaternion_normalize(q_wxyz)
    w, x, y, z = q
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    if not math.isfinite(siny_cosp) or not math.isfinite(cosy_cosp):
        return float(fallback_yaw)
    return math.atan2(siny_cosp, cosy_cosp)


def body_rates_from_quaternion_samples(
    q_now_wxyz: np.ndarray,
    q_next_wxyz: np.ndarray,
    dt: float,
) -> np.ndarray:
    if dt <= 1e-9:
        return np.zeros(3, dtype=float)

    q_now = quaternion_normalize(q_now_wxyz)
    q_next = align_quaternion_sign(q_next_wxyz, q_now)

    q_delta = quaternion_multiply(quaternion_conjugate(q_now), q_next)
    q_delta = quaternion_normalize(q_delta)
    angle = 2.0 * math.atan2(np.linalg.norm(q_delta[1:]), max(q_delta[0], 1e-9))
    if angle < 1e-9:
        return np.zeros(3, dtype=float)

    axis = _normalize(q_delta[1:], np.array([1.0, 0.0, 0.0], dtype=float))
    return axis * (angle / dt)


def body_torque_from_rates(
    body_rates_now: np.ndarray,
    body_rates_next: np.ndarray,
    dt: float,
    inertia_diag: Iterable[float],
) -> np.ndarray:
    omega_now = np.asarray(body_rates_now, dtype=float)
    omega_next = np.asarray(body_rates_next, dtype=float)
    inertia = np.diag(np.asarray(list(inertia_diag), dtype=float))
    omega_dot = np.zeros(3, dtype=float) if dt <= 1e-9 else (omega_next - omega_now) / dt
    return inertia @ omega_dot + np.cross(omega_now, inertia @ omega_now)


def motor_thrust_feedforward_from_wrench(
    total_thrust_n: float,
    body_torque_nm: np.ndarray,
    arm_length_m: float,
    yaw_moment_coeff: float,
    max_total_thrust_n: float,
) -> np.ndarray:
    arm_xy = float(arm_length_m) / math.sqrt(2.0)
    allocation = np.array(
        [
            [1.0, 1.0, 1.0, 1.0],
            [-arm_xy, arm_xy, arm_xy, -arm_xy],
            [arm_xy, -arm_xy, arm_xy, -arm_xy],
            [yaw_moment_coeff, yaw_moment_coeff, -yaw_moment_coeff, -yaw_moment_coeff],
        ],
        dtype=float,
    )
    wrench = np.array(
        [float(total_thrust_n), body_torque_nm[0], body_torque_nm[1], body_torque_nm[2]],
        dtype=float,
    )
    thrusts = np.linalg.solve(allocation, wrench)
    max_motor = float(max_total_thrust_n) / 4.0
    return np.clip(thrusts, 0.0, max_motor)


if __name__ == "__main__":
    accel = np.array([0.1, -0.2, 0.3], dtype=float)
    q0 = quaternion_from_accel_and_yaw_ned(accel, yaw=0.2, gravity=9.81)
    q1 = quaternion_from_accel_and_yaw_ned(
        accel + np.array([0.0, 0.05, 0.0]),
        yaw=0.25,
        gravity=9.81,
    )
    rates = body_rates_from_quaternion_samples(q0, q1, 0.05)
    thrusts = motor_thrust_feedforward_from_wrench(
        total_thrust_n=12.0,
        body_torque_nm=np.array([0.1, -0.1, 0.02], dtype=float),
        arm_length_m=0.24,
        yaw_moment_coeff=0.016,
        max_total_thrust_n=40.0,
    )
    print("q0 shape:", q0.shape)
    print("rates:", rates)
    print("thrusts:", thrusts)
