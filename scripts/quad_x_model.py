#!/usr/bin/env python3

from pathlib import Path

import casadi as ca
import numpy as np
import yaml
from acados_template import AcadosModel, AcadosOcp


def load_config(config_path: Path) -> dict:
    with config_path.open("r", encoding="utf-8") as handle:
        return yaml.safe_load(handle)["px4nmpc_node"]["ros__parameters"]


def quaternion_derivative(q, w):
    omega = ca.vertcat(
        ca.horzcat(0, -w[0], -w[1], -w[2]),
        ca.horzcat(w[0], 0, w[2], -w[1]),
        ca.horzcat(w[1], -w[2], 0, w[0]),
        ca.horzcat(w[2], w[1], -w[0], 0),
    )
    return 0.5 * omega @ q


def quaternion_to_rotation(q):
    qw, qx, qy, qz = q[0], q[1], q[2], q[3]
    return ca.vertcat(
        ca.horzcat(1 - 2 * (qy ** 2 + qz ** 2), 2 * (qx * qy - qz * qw), 2 * (qx * qz + qy * qw)),
        ca.horzcat(2 * (qx * qy + qz * qw), 1 - 2 * (qx ** 2 + qz ** 2), 2 * (qy * qz - qx * qw)),
        ca.horzcat(2 * (qx * qz - qy * qw), 2 * (qy * qz + qx * qw), 1 - 2 * (qx ** 2 + qy ** 2)),
    )


def export_quad_x_ocp(config_path: Path) -> AcadosOcp:
    config = load_config(config_path)
    controller = config["controller"]
    vehicle = config["vehicle"]
    motors = config["motors"]
    weights = config["weights"]
    limits = config["limits"]

    model = AcadosModel()
    model.name = "quad_x_nmpc"

    px = ca.SX.sym("px")
    py = ca.SX.sym("py")
    pz = ca.SX.sym("pz")
    vx = ca.SX.sym("vx")
    vy = ca.SX.sym("vy")
    vz = ca.SX.sym("vz")
    qw = ca.SX.sym("qw")
    qx = ca.SX.sym("qx")
    qy = ca.SX.sym("qy")
    qz = ca.SX.sym("qz")
    wx = ca.SX.sym("wx")
    wy = ca.SX.sym("wy")
    wz = ca.SX.sym("wz")
    x = ca.vertcat(px, py, pz, vx, vy, vz, qw, qx, qy, qz, wx, wy, wz)

    u1 = ca.SX.sym("u1")
    u2 = ca.SX.sym("u2")
    u3 = ca.SX.sym("u3")
    u4 = ca.SX.sym("u4")
    u = ca.vertcat(u1, u2, u3, u4)

    xdot = ca.SX.sym("xdot", 13)

    mass = float(vehicle["mass_kg"])
    gravity = float(vehicle["gravity"])
    arm_length = float(vehicle["arm_length_m"])
    yaw_moment_coeff = float(vehicle["yaw_moment_coeff"])
    max_total_thrust_n = float(motors["max_total_thrust_n"])
    max_motor_thrust_n = max_total_thrust_n / 4.0
    arm_xy = arm_length / (2.0 ** 0.5)

    inertia = ca.diag(
        ca.vertcat(
            float(vehicle["inertia"]["xx"]),
            float(vehicle["inertia"]["yy"]),
            float(vehicle["inertia"]["zz"]),
        )
    )
    omega = ca.vertcat(wx, wy, wz)
    q = ca.vertcat(qw, qx, qy, qz)
    rotation = quaternion_to_rotation(q)

    motor_forces = max_motor_thrust_n * u
    total_thrust = ca.sum1(motor_forces)
    thrust_body = ca.vertcat(0.0, 0.0, -total_thrust)
    torque_body = ca.vertcat(
        arm_xy * (motor_forces[0] - motor_forces[1] - motor_forces[2] + motor_forces[3]),
        arm_xy * (-motor_forces[0] - motor_forces[1] + motor_forces[2] + motor_forces[3]),
        yaw_moment_coeff * (motor_forces[0] - motor_forces[1] + motor_forces[2] - motor_forces[3]),
    )

    accel_world = ca.vertcat(0.0, 0.0, gravity) + rotation @ (thrust_body / mass)
    omega_dot = ca.solve(inertia, torque_body - ca.cross(omega, inertia @ omega))
    q_dot = quaternion_derivative(q, omega)

    f_expl = ca.vertcat(vx, vy, vz, accel_world, q_dot, omega_dot)
    model.x = x
    model.xdot = xdot
    model.u = u
    model.f_expl_expr = f_expl
    model.f_impl_expr = xdot - f_expl

    ocp = AcadosOcp()
    ocp.model = model
    ocp.solver_options.N_horizon = int(controller["steps"])
    ocp.solver_options.tf = float(controller["prediction_horizon_s"])

    ocp.cost.cost_type = "NONLINEAR_LS"
    ocp.cost.cost_type_0 = "NONLINEAR_LS"
    ocp.cost.cost_type_e = "NONLINEAR_LS"
    ocp.model.cost_y_expr = ca.vertcat(x, u)
    ocp.model.cost_y_expr_0 = ca.vertcat(x, u)
    ocp.model.cost_y_expr_e = x
    ocp.cost.yref = np.zeros((13 + 4,))
    ocp.cost.yref_0 = np.zeros((13 + 4,))
    ocp.cost.yref_e = np.zeros((13,))

    stage_weights = (
        list(weights["position"])
        + list(weights["velocity"])
        + list(weights["attitude"])
        + list(weights["body_rate"])
        + list(weights["input"])
    )
    terminal_weights = (
        list(weights["terminal_position"])
        + list(weights["velocity"])
        + list(weights["attitude"])
        + list(weights["body_rate"])
    )
    ocp.cost.W = np.diag(np.array(stage_weights, dtype=float))
    ocp.cost.W_0 = np.diag(np.array(stage_weights, dtype=float))
    ocp.cost.W_e = np.diag(np.array(terminal_weights, dtype=float))

    ocp.constraints.lbu = np.array([float(motors["min_throttle"])] * 4)
    ocp.constraints.ubu = np.array([float(motors["max_throttle"])] * 4)
    ocp.constraints.idxbu = np.array([0, 1, 2, 3])
    ocp.constraints.x0 = np.zeros((13,))

    max_body_rate = limits["max_body_rate_rad_s"]
    ocp.constraints.lbx = np.array(
        [-float(max_body_rate[0]), -float(max_body_rate[1]), -float(max_body_rate[2])]
    )
    ocp.constraints.ubx = np.array(
        [float(max_body_rate[0]), float(max_body_rate[1]), float(max_body_rate[2])]
    )
    ocp.constraints.idxbx = np.array([10, 11, 12])

    ocp.solver_options.qp_solver = "FULL_CONDENSING_QPOASES"
    ocp.solver_options.hessian_approx = "GAUSS_NEWTON"
    ocp.solver_options.integrator_type = "ERK"
    ocp.solver_options.nlp_solver_type = "SQP_RTI"
    ocp.solver_options.sim_method_num_stages = 4
    ocp.solver_options.sim_method_num_steps = 1
    return ocp
