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

  double min_throttle{0.0};
  double max_throttle{1.0};
  double hover_throttle{0.35};
  double max_total_thrust_n{40.0};

  std::array<double, 3> max_body_rate_rad_s{{6.0, 6.0, 3.0}};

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

struct Wrench
{
  double total_thrust_n{0.0};
  Eigen::Vector3d body_torque_nm{Eigen::Vector3d::Zero()};
};

inline double clamp_scalar(double value, double lower, double upper)
{
  return std::min(std::max(value, lower), upper);
}

inline std::array<double, kInputDim> clamp_throttles(
  const std::array<double, kInputDim> & u,
  const ControllerParams & params)
{
  std::array<double, kInputDim> clamped{};
  for (int i = 0; i < kInputDim; ++i) {
    clamped[i] = clamp_scalar(u[i], params.min_throttle, params.max_throttle);
  }
  return clamped;
}

inline double per_motor_max_thrust_n(const ControllerParams & params)
{
  return params.max_total_thrust_n / static_cast<double>(kInputDim);
}

inline Wrench quad_x_wrench_from_normalized_throttle(
  const std::array<double, kInputDim> & u,
  const ControllerParams & params)
{
  const auto u_sat = clamp_throttles(u, params);
  const double f_max = per_motor_max_thrust_n(params);
  std::array<double, kInputDim> f{};
  for (int i = 0; i < kInputDim; ++i) {
    f[i] = u_sat[i] * f_max;
  }

  const double arm_xy = params.arm_length_m / std::sqrt(2.0);
  Wrench wrench{};
  wrench.total_thrust_n = f[0] + f[1] + f[2] + f[3];
  wrench.body_torque_nm.x() = arm_xy * (f[0] - f[1] - f[2] + f[3]);
  wrench.body_torque_nm.y() = arm_xy * (-f[0] - f[1] + f[2] + f[3]);
  wrench.body_torque_nm.z() = params.yaw_moment_coeff * (f[0] - f[1] + f[2] - f[3]);
  return wrench;
}

inline double collective_thrust_normalized(const std::array<double, kInputDim> & u)
{
  double sum = 0.0;
  for (double value : u) {
    sum += value;
  }
  return clamp_scalar(sum / static_cast<double>(kInputDim), 0.0, 1.0);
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

inline std::array<double, kStageCostDim> make_stage_reference(
  const TrajectoryReference & reference,
  const ControllerParams & params,
  const Eigen::Quaterniond & current_q_body_to_ned)
{
  const auto x_ref = make_reference_state_vector(reference, params, current_q_body_to_ned);
  std::array<double, kStageCostDim> yref{};
  std::copy(x_ref.begin(), x_ref.end(), yref.begin());
  yref[kStateDim + 0] = params.hover_throttle;
  yref[kStateDim + 1] = params.hover_throttle;
  yref[kStateDim + 2] = params.hover_throttle;
  yref[kStateDim + 3] = params.hover_throttle;
  return yref;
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
