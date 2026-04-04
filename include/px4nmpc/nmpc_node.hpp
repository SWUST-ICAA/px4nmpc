#pragma once

#include "px4nmpc/common.hpp"
#include "px4nmpc/nmpc_solver.hpp"

#include <px4_msgs/msg/actuator_motors.hpp>
#include <px4_msgs/msg/offboard_control_mode.hpp>
#include <px4_msgs/msg/trajectory_setpoint.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>
#include <px4_msgs/msg/vehicle_odometry.hpp>
#include <px4_msgs/msg/vehicle_thrust_setpoint.hpp>
#include <rclcpp/rclcpp.hpp>

#include <optional>

namespace px4nmpc
{

class NmpcNode : public rclcpp::Node
{
public:
  NmpcNode();

private:
  ControllerParams load_parameters();
  void odometry_callback(const px4_msgs::msg::VehicleOdometry::SharedPtr msg);
  void reference_callback(const px4_msgs::msg::TrajectorySetpoint::SharedPtr msg);
  void control_loop();
  void publish_offboard_control_mode(uint64_t timestamp_us) const;
  void publish_actuator_motors(
    uint64_t timestamp_us,
    uint64_t timestamp_sample_us,
    const std::array<double, kInputDim> & throttles) const;
  void publish_vehicle_thrust_setpoint(
    uint64_t timestamp_us,
    uint64_t timestamp_sample_us,
    const std::array<double, kInputDim> & throttles) const;
  void publish_vehicle_command(uint16_t command, float param1 = 0.0F, float param2 = 0.0F);

  ControllerParams params_;
  NmpcSolver solver_;

  rclcpp::Subscription<px4_msgs::msg::VehicleOdometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<px4_msgs::msg::TrajectorySetpoint>::SharedPtr ref_sub_;
  rclcpp::Publisher<px4_msgs::msg::OffboardControlMode>::SharedPtr offboard_mode_pub_;
  rclcpp::Publisher<px4_msgs::msg::ActuatorMotors>::SharedPtr actuator_pub_;
  rclcpp::Publisher<px4_msgs::msg::VehicleThrustSetpoint>::SharedPtr thrust_pub_;
  rclcpp::Publisher<px4_msgs::msg::VehicleCommand>::SharedPtr command_pub_;
  rclcpp::TimerBase::SharedPtr timer_;

  std::optional<NmpcState> latest_state_;
  std::optional<TrajectoryReference> latest_reference_;
  uint64_t offboard_setpoint_counter_{0};
};

}  // namespace px4nmpc
