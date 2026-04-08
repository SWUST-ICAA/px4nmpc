#pragma once

#include "px4nmpc/common.hpp"
#include "px4nmpc/msg/reference_trajectory.hpp"
#include "px4nmpc/nmpc_solver.hpp"

#include <px4_msgs/msg/actuator_motors.hpp>
#include <px4_msgs/msg/offboard_control_mode.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>
#include <px4_msgs/msg/vehicle_odometry.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>
#include <px4_msgs/msg/vehicle_thrust_setpoint.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>

#include <optional>

namespace px4nmpc
{

class NmpcNode : public rclcpp::Node
{
public:
  enum class FlightPhase
  {
    WAIT_FOR_ODOM = 0,
    REQUEST_OFFBOARD,
    WAIT_FOR_MANUAL_ARM,
    TAKEOFF,
    WAIT_FOR_TRAJECTORY,
    TRACK_TRAJECTORY
  };
  NmpcNode();

private:
  ControllerParams load_parameters();
  void odometry_callback(const px4_msgs::msg::VehicleOdometry::SharedPtr msg);
  void vehicle_status_callback(const px4_msgs::msg::VehicleStatus::SharedPtr msg);
  void reference_callback(const px4nmpc::msg::ReferenceTrajectory::SharedPtr msg);
  void control_loop();
  bool has_required_state() const;
  bool is_offboard_active() const;
  bool is_armed() const;
  bool has_fresh_horizon() const;
  bool horizon_matches_solver_shape(const TrajectoryReferenceHorizon & horizon) const;
  uint64_t current_timestamp_us() const;
  void set_phase(FlightPhase new_phase);
  void initialize_takeoff_reference(const NmpcState & state);
  void initialize_hover_reference(const NmpcState & state);
  void publish_planner_start() const;
  void publish_tracking_command(
    const NmpcState & state,
    const TrajectoryReferencePoint & reference_point);
  void publish_tracking_command(
    const NmpcState & state,
    const TrajectoryReferenceHorizon & reference_horizon);
  void publish_offboard_control_mode(uint64_t timestamp_us) const;
  void publish_actuator_motors(
    uint64_t timestamp_us,
    uint64_t timestamp_sample_us,
    const std::array<double, kInputDim> & motor_thrusts_n) const;
  void publish_vehicle_thrust_setpoint(
    uint64_t timestamp_us,
    uint64_t timestamp_sample_us,
    const std::array<double, kInputDim> & motor_thrusts_n) const;
  void publish_vehicle_command(uint16_t command, float param1 = 0.0F, float param2 = 0.0F);

  ControllerParams params_;
  NmpcSolver solver_;

  rclcpp::Subscription<px4_msgs::msg::VehicleOdometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<px4_msgs::msg::VehicleStatus>::SharedPtr vehicle_status_sub_;
  rclcpp::Subscription<px4nmpc::msg::ReferenceTrajectory>::SharedPtr ref_sub_;
  rclcpp::Publisher<px4_msgs::msg::OffboardControlMode>::SharedPtr offboard_mode_pub_;
  rclcpp::Publisher<px4_msgs::msg::ActuatorMotors>::SharedPtr actuator_pub_;
  rclcpp::Publisher<px4_msgs::msg::VehicleThrustSetpoint>::SharedPtr thrust_pub_;
  rclcpp::Publisher<px4_msgs::msg::VehicleCommand>::SharedPtr command_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr planner_start_pub_;
  rclcpp::TimerBase::SharedPtr timer_;

  std::optional<NmpcState> latest_state_;
  std::optional<px4_msgs::msg::VehicleStatus> latest_vehicle_status_;
  std::optional<TrajectoryReferenceHorizon> latest_reference_horizon_;
  TrajectoryReferencePoint hover_reference_;
  FlightPhase phase_{FlightPhase::WAIT_FOR_ODOM};
  bool offboard_was_active_{false};
  bool planner_start_sent_{false};
  double takeoff_height_m_{1.5};
  double takeoff_position_tolerance_m_{0.15};
  double takeoff_velocity_tolerance_m_{0.2};
  double trajectory_timeout_s_{0.5};
  rclcpp::Time last_offboard_request_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_reference_received_time_{0, 0, RCL_ROS_TIME};
};

}  // namespace px4nmpc
