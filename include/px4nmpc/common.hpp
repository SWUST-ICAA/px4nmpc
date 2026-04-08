#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <vector>

namespace px4nmpc
{

constexpr int kStateDim = 13;
constexpr int kInputDim = 4;
constexpr int kStageCostDim = kStateDim + kInputDim;

struct ControllerParams
{
  int rate_hz{100};
  double prediction_horizon_s{1.0};
  int steps{20};

  double mass_kg{1.0};
  double gravity{9.81};
  double arm_length_m{0.12};
  double inertia_xx{0.01};
  double inertia_yy{0.01};
  double inertia_zz{0.02};
  double yaw_moment_coeff{0.01};

  double max_total_thrust_n{40.0};
  double thrust_model_factor{1.0};

  std::array<double, 3> weight_position{{10.0, 10.0, 10.0}};
  std::array<double, 3> weight_velocity{{4.0, 4.0, 4.0}};
  std::array<double, 4> weight_attitude{{3.0, 3.0, 3.0, 1.0}};
  std::array<double, 3> weight_body_rate{{0.2, 0.2, 0.1}};
  std::array<double, 4> weight_input{{0.05, 0.05, 0.05, 0.05}};
  std::array<double, 3> weight_terminal_position{{15.0, 15.0, 15.0}};
};

struct NmpcState
{
  uint64_t timestamp_us{0};
  Eigen::Vector3d position_ned{Eigen::Vector3d::Zero()};
  Eigen::Vector3d velocity_ned{Eigen::Vector3d::Zero()};
  Eigen::Quaterniond q_body_to_ned{Eigen::Quaterniond::Identity()};
  Eigen::Vector3d body_rates_frd{Eigen::Vector3d::Zero()};
};

struct TrajectoryReference
{
  uint64_t timestamp_us{0};
  Eigen::Vector3d position_ned{Eigen::Vector3d::Zero()};
  Eigen::Vector3d velocity_ned{Eigen::Vector3d::Zero()};
  Eigen::Vector3d acceleration_ned{Eigen::Vector3d::Zero()};
  double yaw{0.0};
  double yaw_rate{0.0};
};

struct TrajectoryReferencePoint
{
  uint64_t timestamp_us{0};
  Eigen::Vector3d position_ned{Eigen::Vector3d::Zero()};
  Eigen::Vector3d velocity_ned{Eigen::Vector3d::Zero()};
  Eigen::Vector3d acceleration_ned{Eigen::Vector3d::Zero()};
  Eigen::Quaterniond q_body_to_ned{Eigen::Quaterniond::Identity()};
  Eigen::Vector3d body_rates_frd{Eigen::Vector3d::Zero()};
  std::array<double, kInputDim> u_ref{{0.0, 0.0, 0.0, 0.0}};
};

struct TrajectoryReferenceHorizon
{
  uint64_t timestamp_us{0};
  double dt{0.0};
  std::vector<TrajectoryReferencePoint> points;
};

struct Wrench
{
  double total_thrust_n{0.0};
  Eigen::Vector3d body_torque_nm{Eigen::Vector3d::Zero()};
};

inline double clamp_scalar(double value, double lower, double upper)
{
  return std::min(std::max(value, lower), upper);
}

inline double per_motor_max_thrust_n(const ControllerParams & params)
{
  return params.max_total_thrust_n / static_cast<double>(kInputDim);
}

inline std::array<double, kInputDim> clamp_motor_thrusts(
  const std::array<double, kInputDim> & motor_thrusts_n,
  const ControllerParams & params)
{
  std::array<double, kInputDim> clamped{};
  const double max_motor_thrust_n = per_motor_max_thrust_n(params);
  for (int i = 0; i < kInputDim; ++i) {
    clamped[i] = clamp_scalar(motor_thrusts_n[i], 0.0, max_motor_thrust_n);
  }
  return clamped;
}

inline double hover_motor_thrust_n(const ControllerParams & params)
{
  return params.mass_kg * params.gravity / static_cast<double>(kInputDim);
}

inline std::array<double, kInputDim> motor_thrusts_to_throttles(
  const std::array<double, kInputDim> & motor_thrusts_n,
  const ControllerParams & params)
{
  const auto thrusts_sat = clamp_motor_thrusts(motor_thrusts_n, params);
  const double max_motor_thrust_n = per_motor_max_thrust_n(params);
  const double thrust_model_factor = clamp_scalar(params.thrust_model_factor, 0.0, 1.0);
  std::array<double, kInputDim> throttles{};
  if (max_motor_thrust_n <= 1e-9) {
    return throttles;
  }

  for (int i = 0; i < kInputDim; ++i) {
    const double rel_thrust = clamp_scalar(thrusts_sat[i] / max_motor_thrust_n, 0.0, 1.0);

    if (thrust_model_factor <= 1e-9) {
      throttles[i] = rel_thrust;

    } else {
      // Match PX4 THR_MDL_FAC inversion:
      // rel_thrust = factor * rel_signal^2 + (1 - factor) * rel_signal
      const double a = thrust_model_factor;
      const double b = 1.0 - thrust_model_factor;
      const double tmp1 = b / (2.0 * a);
      const double tmp2 = (b * b) / (4.0 * a * a);
      throttles[i] = clamp_scalar(-tmp1 + std::sqrt(tmp2 + rel_thrust / a), 0.0, 1.0);
    }
  }
  return throttles;
}

inline Wrench quad_x_wrench_from_motor_thrusts(
  const std::array<double, kInputDim> & motor_thrusts_n,
  const ControllerParams & params)
{
  const auto f = clamp_motor_thrusts(motor_thrusts_n, params);

  const double arm_xy = params.arm_length_m / std::sqrt(2.0);
  Wrench wrench{};
  wrench.total_thrust_n = f[0] + f[1] + f[2] + f[3];
  // x500 / PX4 Quad-X direct actuator order:
  // 0 front-right (CCW), 1 back-left (CCW), 2 front-left (CW), 3 back-right (CW)
  wrench.body_torque_nm.x() = arm_xy * (-f[0] + f[1] + f[2] - f[3]);
  wrench.body_torque_nm.y() = arm_xy * (f[0] - f[1] + f[2] - f[3]);
  wrench.body_torque_nm.z() = params.yaw_moment_coeff * (f[0] + f[1] - f[2] - f[3]);
  return wrench;
}

inline double collective_thrust_normalized_from_motor_thrusts(
  const std::array<double, kInputDim> & motor_thrusts_n,
  const ControllerParams & params)
{
  const auto thrusts_sat = clamp_motor_thrusts(motor_thrusts_n, params);
  double sum = 0.0;
  for (double value : thrusts_sat) {
    sum += value;
  }
  if (params.max_total_thrust_n <= 1e-9) {
    return 0.0;
  }
  return clamp_scalar(sum / params.max_total_thrust_n, 0.0, 1.0);
}

inline Eigen::Quaterniond quaternion_from_yaw_accel_ned(
  double yaw,
  const Eigen::Vector3d & acceleration_ned,
  double gravity)
{
  const Eigen::Vector3d gravity_ned(0.0, 0.0, gravity);
  Eigen::Vector3d z_body_ned = gravity_ned - acceleration_ned;
  if (z_body_ned.norm() < 1e-6) {
    z_body_ned = gravity_ned;
  }
  z_body_ned.normalize();

  const Eigen::Vector3d x_c(std::cos(yaw), std::sin(yaw), 0.0);
  Eigen::Vector3d y_body_ned = z_body_ned.cross(x_c);
  if (y_body_ned.norm() < 1e-6) {
    y_body_ned = Eigen::Vector3d(-std::sin(yaw), std::cos(yaw), 0.0);
  }
  y_body_ned.normalize();
  Eigen::Vector3d x_body_ned = y_body_ned.cross(z_body_ned);
  x_body_ned.normalize();

  Eigen::Matrix3d rotation;
  rotation.col(0) = x_body_ned;
  rotation.col(1) = y_body_ned;
  rotation.col(2) = z_body_ned;
  return Eigen::Quaterniond(rotation).normalized();
}

inline Eigen::Quaterniond align_quaternion_sign(
  const Eigen::Quaterniond & quaternion,
  const Eigen::Quaterniond & anchor)
{
  Eigen::Quaterniond aligned = quaternion.normalized();
  const Eigen::Quaterniond normalized_anchor = anchor.normalized();
  if (normalized_anchor.coeffs().dot(aligned.coeffs()) < 0.0) {
    aligned.coeffs() *= -1.0;
  }
  return aligned;
}

inline std::array<double, kStateDim> make_state_vector(const NmpcState & state)
{
  Eigen::Quaterniond q = state.q_body_to_ned.normalized();
  return {
    state.position_ned.x(), state.position_ned.y(), state.position_ned.z(),
    state.velocity_ned.x(), state.velocity_ned.y(), state.velocity_ned.z(),
    q.w(), q.x(), q.y(), q.z(),
    state.body_rates_frd.x(), state.body_rates_frd.y(), state.body_rates_frd.z()
  };
}

inline std::array<double, kStateDim> make_reference_state_vector(
  const TrajectoryReference & reference,
  const ControllerParams & params,
  const Eigen::Quaterniond & current_q_body_to_ned)
{
  Eigen::Quaterniond q_ref =
    quaternion_from_yaw_accel_ned(reference.yaw, reference.acceleration_ned, params.gravity);
  if (current_q_body_to_ned.coeffs().dot(q_ref.coeffs()) < 0.0) {
    q_ref.coeffs() *= -1.0;
  }

  return {
    reference.position_ned.x(), reference.position_ned.y(), reference.position_ned.z(),
    reference.velocity_ned.x(), reference.velocity_ned.y(), reference.velocity_ned.z(),
    q_ref.w(), q_ref.x(), q_ref.y(), q_ref.z(),
    0.0, 0.0, reference.yaw_rate
  };
}

inline std::array<double, kStateDim> make_reference_state_vector(
  const TrajectoryReferencePoint & reference)
{
  Eigen::Quaterniond q = reference.q_body_to_ned.normalized();
  return {
    reference.position_ned.x(), reference.position_ned.y(), reference.position_ned.z(),
    reference.velocity_ned.x(), reference.velocity_ned.y(), reference.velocity_ned.z(),
    q.w(), q.x(), q.y(), q.z(),
    reference.body_rates_frd.x(), reference.body_rates_frd.y(), reference.body_rates_frd.z()
  };
}

inline std::array<double, kStateDim> make_reference_state_vector(
  const TrajectoryReferencePoint & reference,
  const Eigen::Quaterniond & anchor_q_body_to_ned)
{
  TrajectoryReferencePoint aligned_reference = reference;
  aligned_reference.q_body_to_ned =
    align_quaternion_sign(reference.q_body_to_ned, anchor_q_body_to_ned);
  return make_reference_state_vector(aligned_reference);
}

inline std::array<double, kStageCostDim> make_stage_reference(
  const TrajectoryReference & reference,
  const ControllerParams & params,
  const Eigen::Quaterniond & current_q_body_to_ned)
{
  const auto x_ref = make_reference_state_vector(reference, params, current_q_body_to_ned);
  std::array<double, kStageCostDim> yref{};
  std::copy(x_ref.begin(), x_ref.end(), yref.begin());
  const double hover_force_n = hover_motor_thrust_n(params);
  yref[kStateDim + 0] = hover_force_n;
  yref[kStateDim + 1] = hover_force_n;
  yref[kStateDim + 2] = hover_force_n;
  yref[kStateDim + 3] = hover_force_n;
  return yref;
}

inline std::array<double, kStageCostDim> make_stage_reference(
  const TrajectoryReferencePoint & reference)
{
  const auto x_ref = make_reference_state_vector(reference);
  std::array<double, kStageCostDim> yref{};
  std::copy(x_ref.begin(), x_ref.end(), yref.begin());
  std::copy(reference.u_ref.begin(), reference.u_ref.end(), yref.begin() + kStateDim);
  return yref;
}

inline std::array<double, kStageCostDim> make_stage_reference(
  const TrajectoryReferencePoint & reference,
  const Eigen::Quaterniond & anchor_q_body_to_ned)
{
  const auto x_ref = make_reference_state_vector(reference, anchor_q_body_to_ned);
  std::array<double, kStageCostDim> yref{};
  std::copy(x_ref.begin(), x_ref.end(), yref.begin());
  std::copy(reference.u_ref.begin(), reference.u_ref.end(), yref.begin() + kStateDim);
  return yref;
}

inline std::vector<std::array<double, kInputDim>> shift_warm_start_sequence(
  const std::vector<std::array<double, kInputDim>> & previous_sequence,
  const std::array<double, kInputDim> & fallback_input,
  int steps)
{
  if (steps <= 0) {
    return {};
  }

  std::vector<std::array<double, kInputDim>> shifted(static_cast<size_t>(steps), fallback_input);
  if (previous_sequence.size() != static_cast<size_t>(steps)) {
    return shifted;
  }

  for (int stage = 0; stage < steps - 1; ++stage) {
    shifted[static_cast<size_t>(stage)] = previous_sequence[static_cast<size_t>(stage + 1)];
  }
  shifted.back() = previous_sequence.back();
  return shifted;
}

inline std::vector<double> make_stage_weight_matrix(const ControllerParams & params)
{
  std::vector<double> weights(kStageCostDim * kStageCostDim, 0.0);
  auto set_diag = [&weights](int idx, double value) {
      weights[idx * kStageCostDim + idx] = value;
    };
  for (int i = 0; i < 3; ++i) {
    set_diag(i, params.weight_position[i]);
    set_diag(3 + i, params.weight_velocity[i]);
    set_diag(10 + i, params.weight_body_rate[i]);
    set_diag(13 + i, params.weight_input[i]);
  }
  set_diag(6, params.weight_attitude[0]);
  set_diag(7, params.weight_attitude[1]);
  set_diag(8, params.weight_attitude[2]);
  set_diag(9, params.weight_attitude[3]);
  set_diag(16, params.weight_input[3]);
  return weights;
}

inline std::vector<double> make_terminal_weight_matrix(const ControllerParams & params)
{
  std::vector<double> weights(kStateDim * kStateDim, 0.0);
  auto set_diag = [&weights](int idx, double value) {
      weights[idx * kStateDim + idx] = value;
    };
  for (int i = 0; i < 3; ++i) {
    set_diag(i, params.weight_terminal_position[i]);
    set_diag(3 + i, params.weight_velocity[i]);
    set_diag(10 + i, params.weight_body_rate[i]);
  }
  set_diag(6, params.weight_attitude[0]);
  set_diag(7, params.weight_attitude[1]);
  set_diag(8, params.weight_attitude[2]);
  set_diag(9, params.weight_attitude[3]);
  return weights;
}

}  // namespace px4nmpc
