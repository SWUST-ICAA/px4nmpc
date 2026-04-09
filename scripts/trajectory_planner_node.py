#!/usr/bin/env python3

import math
import os
import sys
from typing import Callable, Optional, Tuple

import numpy as np
import rclpy
from px4_msgs.msg import VehicleOdometry
from px4nmpc.msg import ReferencePoint, ReferenceTrajectory
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Bool


SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
if SCRIPT_DIR not in sys.path:
    sys.path.append(SCRIPT_DIR)

from reference_dynamics import (  # noqa: E402
    align_quaternion_sign,
    body_rates_from_quaternion_samples,
    body_torque_from_rates,
    motor_thrust_feedforward_from_wrench,
    quaternion_from_accel_and_yaw_ned,
    yaw_from_quaternion_wxyz,
    yaw_from_velocity_ned,
)
from trajectory_library import (  # noqa: E402
    apply_time_reparameterization,
    get_trajectory_generator,
    ramped_path_profile,
)


def _seconds_to_duration_fields(seconds: float) -> Tuple[int, int]:
    total_ns = max(0, int(round(float(seconds) * 1.0e9)))
    return total_ns // 1000000000, total_ns % 1000000000


class TrajectoryPlannerNode(Node):
    def __init__(self) -> None:
        super().__init__("trajectory_planner_node")

        self.declare_parameter("controller.prediction_horizon_s", 1.0)
        self.declare_parameter("controller.steps", 20)
        self.declare_parameter("vehicle.mass_kg", 1.0)
        self.declare_parameter("vehicle.gravity", 9.81)
        self.declare_parameter("vehicle.arm_length_m", 0.12)
        self.declare_parameter("vehicle.yaw_moment_coeff", 0.01)
        self.declare_parameter("vehicle.inertia.xx", 0.01)
        self.declare_parameter("vehicle.inertia.yy", 0.01)
        self.declare_parameter("vehicle.inertia.zz", 0.02)
        self.declare_parameter("motors.max_total_thrust_n", 40.0)

        self.declare_parameter("planner.publish_rate_hz", 50.0)
        self.declare_parameter("planner.trajectory_type", "circle")
        self.declare_parameter("planner.radius", 1.5)
        self.declare_parameter("planner.speed", 1.0)
        self.declare_parameter("planner.period_s", 6.0)
        self.declare_parameter("planner.lissajous_x_amplitude_m", 1.5)
        self.declare_parameter("planner.lissajous_y_amplitude_m", 0.75)
        self.declare_parameter("planner.base_height_ned", -1.5)
        self.declare_parameter("planner.tilt_angle_deg", 20.0)
        self.declare_parameter("planner.yaw_mode", "track_velocity")
        self.declare_parameter("planner.speed_ramp_time_s", 2.0)

        self.enabled = False
        self.start_time_s = 0.0
        self.latest_position_ned: Optional[np.ndarray] = None
        self.latest_yaw_rad: Optional[float] = None
        self.active_center_ned: Optional[np.ndarray] = None
        self.active_base_height_ned = 0.0
        self.locked_yaw_rad = 0.0

        self.steps = int(self.get_parameter("controller.steps").value)
        self.prediction_horizon_s = float(
            self.get_parameter("controller.prediction_horizon_s").value
        )
        self.horizon_dt = self.prediction_horizon_s / max(self.steps, 1)
        self.mass_kg = float(self.get_parameter("vehicle.mass_kg").value)
        self.gravity = float(self.get_parameter("vehicle.gravity").value)
        self.arm_length_m = float(self.get_parameter("vehicle.arm_length_m").value)
        self.yaw_moment_coeff = float(self.get_parameter("vehicle.yaw_moment_coeff").value)
        self.inertia_diag = np.array(
            [
                float(self.get_parameter("vehicle.inertia.xx").value),
                float(self.get_parameter("vehicle.inertia.yy").value),
                float(self.get_parameter("vehicle.inertia.zz").value),
            ],
            dtype=float,
        )
        self.max_total_thrust_n = float(self.get_parameter("motors.max_total_thrust_n").value)

        self.publish_rate_hz = float(self.get_parameter("planner.publish_rate_hz").value)
        self.trajectory_type = str(self.get_parameter("planner.trajectory_type").value)
        self.radius = float(self.get_parameter("planner.radius").value)
        self.speed = float(self.get_parameter("planner.speed").value)
        self.period_s = float(self.get_parameter("planner.period_s").value)
        self.lissajous_x_amplitude_m = float(
            self.get_parameter("planner.lissajous_x_amplitude_m").value
        )
        self.lissajous_y_amplitude_m = float(
            self.get_parameter("planner.lissajous_y_amplitude_m").value
        )
        self.base_height_ned = float(self.get_parameter("planner.base_height_ned").value)
        self.tilt_angle_rad = math.radians(
            float(self.get_parameter("planner.tilt_angle_deg").value)
        )
        self.yaw_mode = str(self.get_parameter("planner.yaw_mode").value)
        self.speed_ramp_time_s = float(self.get_parameter("planner.speed_ramp_time_s").value)
        self.trajectory_generator: Callable = get_trajectory_generator(self.trajectory_type)

        self.publisher_ = self.create_publisher(ReferenceTrajectory, "reference/trajectory", 10)
        self.odom_sub_ = self.create_subscription(
            VehicleOdometry,
            "/fmu/out/vehicle_odometry",
            self.odometry_callback,
            qos_profile_sensor_data,
        )
        self.start_sub_ = self.create_subscription(Bool, "planner/start", self.start_callback, 10)
        self.timer_ = self.create_timer(1.0 / max(self.publish_rate_hz, 1.0), self.timer_callback)

    def odometry_callback(self, msg: VehicleOdometry) -> None:
        if msg.pose_frame != VehicleOdometry.POSE_FRAME_NED:
            self.get_logger().warning(
                f"vehicle_odometry pose_frame is not NED: {msg.pose_frame}"
            )
            return
        self.latest_position_ned = np.array(msg.position, dtype=float)
        self.latest_yaw_rad = yaw_from_quaternion_wxyz(np.array(msg.q, dtype=float))

    def _trajectory_start_offset_ned(self) -> np.ndarray:
        if self.trajectory_type in ("circle", "tilted_circle"):
            return np.array([self.radius, 0.0, 0.0], dtype=float)
        return np.zeros(3, dtype=float)

    def _initialize_runtime_anchor(self, start_position_ned: np.ndarray) -> None:
        self.active_center_ned = np.asarray(start_position_ned, dtype=float).copy()
        self.active_center_ned -= self._trajectory_start_offset_ned()
        self.active_base_height_ned = float(start_position_ned[2])

    def start_callback(self, msg: Bool) -> None:
        if msg.data and not self.enabled:
            if self.latest_position_ned is None:
                self.get_logger().warning(
                    "Planner start requested before a NED vehicle_odometry sample was received"
                )
                return
            if self.yaw_mode == "fixed":
                if self.latest_yaw_rad is None:
                    self.get_logger().warning(
                        "Planner start requested before a valid vehicle yaw sample was received"
                    )
                    return
                self.locked_yaw_rad = float(self.latest_yaw_rad)
                self.get_logger().info(
                    f"Locked planner fixed yaw to {math.degrees(self.locked_yaw_rad):.1f} deg"
                )
            self._initialize_runtime_anchor(self.latest_position_ned)
            self.enabled = True
            self.start_time_s = self.get_clock().now().nanoseconds / 1.0e9
            self.get_logger().info("Planner enabled")

    def _sample_path(self, sample_time_s: float) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
        center_ned = self.active_center_ned
        if center_ned is None:
            raise RuntimeError("Trajectory planner enabled before runtime center was initialized")

        if self.trajectory_type in ("circle", "figure_eight"):
            if self.trajectory_type == "figure_eight":
                return self.trajectory_generator(
                    sample_time_s,
                    self.lissajous_x_amplitude_m,
                    self.lissajous_y_amplitude_m,
                    self.period_s,
                    center_ned,
                    self.active_base_height_ned,
                )
            return self.trajectory_generator(
                sample_time_s,
                self.radius,
                self.speed,
                center_ned,
                self.active_base_height_ned,
            )

        if self.trajectory_type == "tilted_figure_eight":
            return self.trajectory_generator(
                sample_time_s,
                self.lissajous_x_amplitude_m,
                self.lissajous_y_amplitude_m,
                self.period_s,
                center_ned,
                self.tilt_angle_rad,
            )

        return self.trajectory_generator(
            sample_time_s,
            self.radius,
            self.speed,
            center_ned,
            self.tilt_angle_rad,
        )

    def _yaw_reference(self, velocity_ned: np.ndarray, fallback_yaw: float) -> float:
        if self.yaw_mode == "track_velocity":
            return yaw_from_velocity_ned(velocity_ned, fallback_yaw)
        if self.yaw_mode == "fixed":
            return self.locked_yaw_rad
        return 0.0

    def timer_callback(self) -> None:
        if not self.enabled:
            return

        now_s = self.get_clock().now().nanoseconds / 1.0e9
        elapsed_s = now_s - self.start_time_s

        sample_profiles = [
            ramped_path_profile(
                elapsed_s + index * self.horizon_dt,
                self.speed_ramp_time_s,
            )
            for index in range(self.steps + 1)
        ]

        positions = []
        velocities = []
        accelerations = []
        quaternions = []
        yaw_ref = 0.0

        for sample_time_s, path_time_rate, path_time_accel in sample_profiles:
            position_ned, velocity_path_ned, acceleration_path_ned = self._sample_path(
                sample_time_s
            )
            velocity_ned, acceleration_ned = apply_time_reparameterization(
                velocity_path_ned,
                acceleration_path_ned,
                path_time_rate,
                path_time_accel,
            )
            yaw_ref = self._yaw_reference(velocity_ned, yaw_ref)
            q_body_to_ned = quaternion_from_accel_and_yaw_ned(
                acceleration_ned, yaw_ref, self.gravity
            )
            if quaternions:
                q_body_to_ned = align_quaternion_sign(q_body_to_ned, quaternions[-1])
            positions.append(position_ned)
            velocities.append(velocity_ned)
            accelerations.append(acceleration_ned)
            quaternions.append(q_body_to_ned)

        body_rates = []
        for index in range(self.steps):
            body_rates.append(
                body_rates_from_quaternion_samples(
                    quaternions[index], quaternions[index + 1], self.horizon_dt
                )
            )
        body_rates.append(body_rates[-1].copy() if body_rates else np.zeros(3, dtype=float))

        trajectory_msg = ReferenceTrajectory()
        trajectory_msg.header.stamp = self.get_clock().now().to_msg()
        trajectory_msg.header.frame_id = "ned"
        trajectory_msg.horizon_length = self.steps + 1
        trajectory_msg.dt = float(self.horizon_dt)

        for index in range(self.steps + 1):
            point_msg = ReferencePoint()
            position_ned = positions[index]
            velocity_ned = velocities[index]
            acceleration_ned = accelerations[index]
            q_body_to_ned = quaternions[index]
            body_rates_now = body_rates[index]
            body_rates_next = body_rates[min(index + 1, self.steps)]

            gravity_ned = np.array([0.0, 0.0, self.gravity], dtype=float)
            total_thrust_n = self.mass_kg * np.linalg.norm(gravity_ned - acceleration_ned)
            body_torque_nm = body_torque_from_rates(
                body_rates_now,
                body_rates_next,
                self.horizon_dt,
                self.inertia_diag,
            )
            u_ref = motor_thrust_feedforward_from_wrench(
                total_thrust_n,
                body_torque_nm,
                self.arm_length_m,
                self.yaw_moment_coeff,
                self.max_total_thrust_n,
            )

            point_msg.position_ned.x = float(position_ned[0])
            point_msg.position_ned.y = float(position_ned[1])
            point_msg.position_ned.z = float(position_ned[2])

            point_msg.velocity_ned.x = float(velocity_ned[0])
            point_msg.velocity_ned.y = float(velocity_ned[1])
            point_msg.velocity_ned.z = float(velocity_ned[2])

            point_msg.acceleration_ned.x = float(acceleration_ned[0])
            point_msg.acceleration_ned.y = float(acceleration_ned[1])
            point_msg.acceleration_ned.z = float(acceleration_ned[2])

            point_msg.q_body_to_ned.w = float(q_body_to_ned[0])
            point_msg.q_body_to_ned.x = float(q_body_to_ned[1])
            point_msg.q_body_to_ned.y = float(q_body_to_ned[2])
            point_msg.q_body_to_ned.z = float(q_body_to_ned[3])

            point_msg.body_rates_frd.x = float(body_rates_now[0])
            point_msg.body_rates_frd.y = float(body_rates_now[1])
            point_msg.body_rates_frd.z = float(body_rates_now[2])

            for motor_index in range(4):
                point_msg.u_ref[motor_index] = float(u_ref[motor_index])

            sec, nanosec = _seconds_to_duration_fields(index * self.horizon_dt)
            point_msg.time_from_start.sec = sec
            point_msg.time_from_start.nanosec = nanosec
            trajectory_msg.points.append(point_msg)

        self.publisher_.publish(trajectory_msg)


def main() -> None:
    rclpy.init()
    node = TrajectoryPlannerNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
