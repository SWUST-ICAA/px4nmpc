#pragma once

#include "px4nmpc/common.hpp"

#include "acados_solver_quad_x_nmpc.h"

#include "acados_c/ocp_nlp_interface.h"

#include <array>
#include <memory>

namespace px4nmpc
{

class NmpcSolver
{
public:
  explicit NmpcSolver(const ControllerParams & params);
  ~NmpcSolver();

  bool initialize();
  std::array<double, kInputDim> solve(
    const NmpcState & state,
    const TrajectoryReferenceHorizon & reference_horizon);

private:
  void set_stage_references(
    const TrajectoryReferenceHorizon & reference_horizon,
    const Eigen::Quaterniond & current_q_body_to_ned);
  void set_stage_weights();
  void set_initial_guess(const NmpcState & state);
  std::array<double, kInputDim> hover_motor_thrusts() const;

  ControllerParams params_;
  quad_x_nmpc_solver_capsule * capsule_{nullptr};
  ocp_nlp_config * nlp_config_{nullptr};
  ocp_nlp_dims * nlp_dims_{nullptr};
  ocp_nlp_in * nlp_in_{nullptr};
  ocp_nlp_out * nlp_out_{nullptr};
  ocp_nlp_solver * nlp_solver_{nullptr};
  bool initialized_{false};
  std::vector<std::array<double, kInputDim>> previous_u_sequence_;
  std::array<double, kInputDim> previous_applied_u_{};
};

}  // namespace px4nmpc
