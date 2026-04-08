#include "px4nmpc/nmpc_solver.hpp"

#include "acados_c/ocp_nlp_interface.h"

#include <algorithm>
#include <stdexcept>
#include <vector>

namespace px4nmpc
{

NmpcSolver::NmpcSolver(const ControllerParams & params)
: params_(params)
{
  previous_applied_u_ = hover_motor_thrusts();
  previous_u_sequence_.assign(static_cast<size_t>(params_.steps), previous_applied_u_);
}

NmpcSolver::~NmpcSolver()
{
  if (capsule_ != nullptr) {
    if (initialized_) {
      quad_x_nmpc_acados_free(capsule_);
    }
    quad_x_nmpc_acados_free_capsule(capsule_);
  }
}

bool NmpcSolver::initialize()
{
  if (initialized_) {
    return true;
  }

  capsule_ = quad_x_nmpc_acados_create_capsule();
  if (capsule_ == nullptr) {
    return false;
  }

  std::vector<double> time_steps(static_cast<size_t>(params_.steps));
  const double dt = params_.prediction_horizon_s / static_cast<double>(params_.steps);
  std::fill(time_steps.begin(), time_steps.end(), dt);

  const int status = quad_x_nmpc_acados_create_with_discretization(
    capsule_, params_.steps, time_steps.data());
  if (status != 0) {
    return false;
  }

  nlp_config_ = quad_x_nmpc_acados_get_nlp_config(capsule_);
  nlp_dims_ = quad_x_nmpc_acados_get_nlp_dims(capsule_);
  nlp_in_ = quad_x_nmpc_acados_get_nlp_in(capsule_);
  nlp_out_ = quad_x_nmpc_acados_get_nlp_out(capsule_);
  nlp_solver_ = quad_x_nmpc_acados_get_nlp_solver(capsule_);
  initialized_ = true;

  set_stage_weights();
  return true;
}

void NmpcSolver::set_stage_weights()
{
  const auto stage_w = make_stage_weight_matrix(params_);
  const auto terminal_w = make_terminal_weight_matrix(params_);

  for (int stage = 0; stage < params_.steps; ++stage) {
    ocp_nlp_cost_model_set(
      nlp_config_, nlp_dims_, nlp_in_, stage, "W",
      const_cast<double *>(stage_w.data()));
  }
  ocp_nlp_cost_model_set(
    nlp_config_, nlp_dims_, nlp_in_, params_.steps, "W", const_cast<double *>(terminal_w.data()));
}

void NmpcSolver::set_stage_references(
  const TrajectoryReferenceHorizon & reference_horizon,
  const Eigen::Quaterniond & current_q_body_to_ned)
{
  Eigen::Quaterniond anchor_q_body_to_ned = current_q_body_to_ned.normalized();
  for (int stage = 0; stage < params_.steps; ++stage) {
    const auto & reference_point = reference_horizon.points.at(static_cast<size_t>(stage));
    const auto yref = make_stage_reference(reference_point, anchor_q_body_to_ned);
    anchor_q_body_to_ned = align_quaternion_sign(
      reference_point.q_body_to_ned, anchor_q_body_to_ned);
    ocp_nlp_cost_model_set(
      nlp_config_, nlp_dims_, nlp_in_, stage, "yref", const_cast<double *>(yref.data()));
  }

  const auto xref = make_reference_state_vector(
    reference_horizon.points.at(static_cast<size_t>(params_.steps)),
    anchor_q_body_to_ned);
  ocp_nlp_cost_model_set(
    nlp_config_, nlp_dims_, nlp_in_, params_.steps, "yref", const_cast<double *>(xref.data()));
}

void NmpcSolver::set_initial_guess(const NmpcState & state)
{
  const auto x0 = make_state_vector(state);
  const auto hover = hover_motor_thrusts();
  const auto shifted_u = shift_warm_start_sequence(previous_u_sequence_, hover, params_.steps);

  for (int stage = 0; stage < params_.steps; ++stage) {
    ocp_nlp_out_set(
      nlp_config_, nlp_dims_, nlp_out_, nlp_in_, stage, "x", const_cast<double *>(x0.data()));
    ocp_nlp_out_set(
      nlp_config_, nlp_dims_, nlp_out_, nlp_in_, stage, "u",
      const_cast<double *>(shifted_u[static_cast<size_t>(stage)].data()));
  }
  ocp_nlp_out_set(
    nlp_config_, nlp_dims_, nlp_out_, nlp_in_, params_.steps, "x", const_cast<double *>(x0.data()));
}

std::array<double, kInputDim> NmpcSolver::hover_motor_thrusts() const
{
  const double hover_force_n = hover_motor_thrust_n(params_);
  return {hover_force_n, hover_force_n, hover_force_n, hover_force_n};
}

std::array<double, kInputDim> NmpcSolver::solve(
  const NmpcState & state,
  const TrajectoryReferenceHorizon & reference_horizon)
{
  if (!initialize()) {
    return hover_motor_thrusts();
  }

  if (reference_horizon.points.size() != static_cast<size_t>(params_.steps + 1)) {
    return hover_motor_thrusts();
  }

  const auto x0 = make_state_vector(state);
  ocp_nlp_constraints_model_set(
    nlp_config_, nlp_dims_, nlp_in_, nlp_out_, 0, "lbx", const_cast<double *>(x0.data()));
  ocp_nlp_constraints_model_set(
    nlp_config_, nlp_dims_, nlp_in_, nlp_out_, 0, "ubx", const_cast<double *>(x0.data()));

  set_stage_references(reference_horizon, state.q_body_to_ned);
  set_initial_guess(state);

  const int status = quad_x_nmpc_acados_solve(capsule_);
  if (status != 0) {
    return previous_applied_u_;
  }

  previous_u_sequence_.assign(static_cast<size_t>(params_.steps), hover_motor_thrusts());
  for (int stage = 0; stage < params_.steps; ++stage) {
    ocp_nlp_out_get(
      nlp_config_, nlp_dims_, nlp_out_, stage, "u",
      previous_u_sequence_[static_cast<size_t>(stage)].data());
    previous_u_sequence_[static_cast<size_t>(stage)] = clamp_motor_thrusts(
      previous_u_sequence_[static_cast<size_t>(stage)], params_);
  }

  const size_t applied_stage = 0U;
  previous_applied_u_ = clamp_motor_thrusts(previous_u_sequence_.at(applied_stage), params_);
  return previous_applied_u_;
}

}  // namespace px4nmpc
