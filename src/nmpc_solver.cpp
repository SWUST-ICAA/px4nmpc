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
  const NmpcState & state,
  const TrajectoryReference & reference)
{
  const auto yref = make_stage_reference(reference, params_, state.q_body_to_ned);
  const auto xref = make_reference_state_vector(reference, params_, state.q_body_to_ned);

  for (int stage = 0; stage < params_.steps; ++stage) {
    ocp_nlp_cost_model_set(
      nlp_config_, nlp_dims_, nlp_in_, stage, "yref", const_cast<double *>(yref.data()));
  }
  ocp_nlp_cost_model_set(
    nlp_config_, nlp_dims_, nlp_in_, params_.steps, "yref", const_cast<double *>(xref.data()));
}

void NmpcSolver::set_initial_guess(const NmpcState & state)
{
  const auto x0 = make_state_vector(state);
  const std::array<double, kInputDim> hover{
    params_.hover_throttle,
    params_.hover_throttle,
    params_.hover_throttle,
    params_.hover_throttle
  };

  for (int stage = 0; stage < params_.steps; ++stage) {
    ocp_nlp_out_set(
      nlp_config_, nlp_dims_, nlp_out_, nlp_in_, stage, "x", const_cast<double *>(x0.data()));
    ocp_nlp_out_set(
      nlp_config_, nlp_dims_, nlp_out_, nlp_in_, stage, "u", const_cast<double *>(hover.data()));
  }
  ocp_nlp_out_set(
    nlp_config_, nlp_dims_, nlp_out_, nlp_in_, params_.steps, "x", const_cast<double *>(x0.data()));
}

std::array<double, kInputDim> NmpcSolver::solve(
  const NmpcState & state,
  const TrajectoryReference & reference)
{
  if (!initialize()) {
    return {params_.hover_throttle, params_.hover_throttle, params_.hover_throttle,
      params_.hover_throttle};
  }

  const auto x0 = make_state_vector(state);
  ocp_nlp_constraints_model_set(
    nlp_config_, nlp_dims_, nlp_in_, nlp_out_, 0, "lbx", const_cast<double *>(x0.data()));
  ocp_nlp_constraints_model_set(
    nlp_config_, nlp_dims_, nlp_in_, nlp_out_, 0, "ubx", const_cast<double *>(x0.data()));

  set_stage_references(state, reference);
  set_initial_guess(state);

  const int status = quad_x_nmpc_acados_solve(capsule_);
  if (status != 0) {
    return {params_.hover_throttle, params_.hover_throttle, params_.hover_throttle,
      params_.hover_throttle};
  }

  std::array<double, kInputDim> u{};
  ocp_nlp_out_get(nlp_config_, nlp_dims_, nlp_out_, 0, "u", u.data());
  return clamp_throttles(u, params_);
}

}  // namespace px4nmpc
