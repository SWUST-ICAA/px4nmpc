#include "px4nmpc/nmpc_node.hpp"

#include <px4_msgs/msg/vehicle_command_ack.hpp>

#include <cmath>
#include <limits>
#include <string>
#include <utility>
#include <vector>

namespace px4nmpc
{

namespace
{

Eigen::Vector3d array3_to_eigen(const std::array<float, 3> & values)
{
  return Eigen::Vector3d(values[0], values[1], values[2]);
}

double sanitize_nan(double value, double fallback = 0.0)
{
  return std::isfinite(value) ? value : fallback;
}

}  // namespace

NmpcNode::NmpcNode()
: Node("px4nmpc_node"),
  params_(load_parameters()),
  solver_(params_)
{
  const auto qos = rclcpp::SensorDataQoS();

  odom_sub_ = create_subscription<px4_msgs::msg::VehicleOdometry>(
    "/fmu/out/vehicle_odometry", qos,
    std::bind(&NmpcNode::odometry_callback, this, std::placeholders::_1));

  ref_sub_ = create_subscription<px4_msgs::msg::TrajectorySetpoint>(
    "reference/trajectory_setpoint", 10,
    std::bind(&NmpcNode::reference_callback, this, std::placeholders::_1));

  offboard_mode_pub_ = create_publisher<px4_msgs::msg::OffboardControlMode>(
    "/fmu/in/offboard_control_mode", 10);
  actuator_pub_ = create_publisher<px4_msgs::msg::ActuatorMotors>("/fmu/in/actuator_motors", 10);
  thrust_pub_ = create_publisher<px4_msgs::msg::VehicleThrustSetpoint>(
    "/fmu/in/vehicle_thrust_setpoint", 10);
  command_pub_ = create_publisher<px4_msgs::msg::VehicleCommand>("/fmu/in/vehicle_command", 10);

  const auto period = std::chrono::milliseconds(1000 / std::max(params_.rate_hz, 1));
  timer_ = create_wall_timer(period, std::bind(&NmpcNode::control_loop, this));

  solver_.initialize();
}

ControllerParams NmpcNode::load_parameters()
{
  ControllerParams params;

  params.rate_hz = declare_parameter<int>("controller.rate_hz", params.rate_hz);
  params.prediction_horizon_s = declare_parameter<double>(
    "controller.prediction_horizon_s", params.prediction_horizon_s);
  params.steps = declare_parameter<int>("controller.steps", params.steps);

  params.mass_kg = declare_parameter<double>("vehicle.mass_kg", params.mass_kg);
  params.gravity = declare_parameter<double>("vehicle.gravity", params.gravity);
  params.arm_length_m = declare_parameter<double>("vehicle.arm_length_m", params.arm_length_m);
  params.inertia_xx = declare_parameter<double>("vehicle.inertia.xx", params.inertia_xx);
  params.inertia_yy = declare_parameter<double>("vehicle.inertia.yy", params.inertia_yy);
  params.inertia_zz = declare_parameter<double>("vehicle.inertia.zz", params.inertia_zz);
  params.yaw_moment_coeff = declare_parameter<double>(
    "vehicle.yaw_moment_coeff", params.yaw_moment_coeff);

  params.min_throttle = declare_parameter<double>("motors.min_throttle", params.min_throttle);
  params.max_throttle = declare_parameter<double>("motors.max_throttle", params.max_throttle);
  params.hover_throttle = declare_parameter<double>("motors.hover_throttle", params.hover_throttle);
  params.max_total_thrust_n = declare_parameter<double>(
    "motors.max_total_thrust_n", params.max_total_thrust_n);

  const auto max_body_rate =
    declare_parameter<std::vector<double>>(
    "limits.max_body_rate_rad_s",
    {params.max_body_rate_rad_s[0], params.max_body_rate_rad_s[1], params.max_body_rate_rad_s[2]});
  for (size_t i = 0; i < std::min<size_t>(3, max_body_rate.size()); ++i) {
    params.max_body_rate_rad_s[i] = max_body_rate[i];
  }

  auto load_vec3 = [this](const std::string & name, std::array<double, 3> & target) {
      const auto values = declare_parameter<std::vector<double>>(
        name, {target[0], target[1], target[2]});
      for (size_t i = 0; i < std::min<size_t>(3, values.size()); ++i) {
        target[i] = values[i];
      }
    };
  auto load_vec4 = [this](const std::string & name, std::array<double, 4> & target) {
      const auto values =
        declare_parameter<std::vector<double>>(name, {target[0], target[1], target[2], target[3]});
      for (size_t i = 0; i < std::min<size_t>(4, values.size()); ++i) {
        target[i] = values[i];
      }
    };

  load_vec3("weights.position", params.weight_position);
  load_vec3("weights.velocity", params.weight_velocity);
  load_vec4("weights.attitude", params.weight_attitude);
  load_vec3("weights.body_rate", params.weight_body_rate);
  load_vec4("weights.input", params.weight_input);
  load_vec3("weights.terminal_position", params.weight_terminal_position);

  return params;
}

void NmpcNode::odometry_callback(const px4_msgs::msg::VehicleOdometry::SharedPtr msg)
{
  if (msg->pose_frame != px4_msgs::msg::VehicleOdometry::POSE_FRAME_NED) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 2000,
      "vehicle_odometry pose_frame is not NED. Current value: %u", msg->pose_frame);
  }

  NmpcState state;
  state.timestamp_us = msg->timestamp;
  state.position_ned = array3_to_eigen(msg->position);
  state.velocity_ned = array3_to_eigen(msg->velocity);
  state.q_body_to_ned = Eigen::Quaterniond(
    sanitize_nan(msg->q[0], 1.0),
    sanitize_nan(msg->q[1], 0.0),
    sanitize_nan(msg->q[2], 0.0),
    sanitize_nan(msg->q[3], 0.0)).normalized();
  state.body_rates_frd = array3_to_eigen(msg->angular_velocity);
  latest_state_ = state;
}

void NmpcNode::reference_callback(const px4_msgs::msg::TrajectorySetpoint::SharedPtr msg)
{
  TrajectoryReference reference;
  reference.timestamp_us = msg->timestamp;
  reference.position_ned = array3_to_eigen(msg->position);
  reference.velocity_ned = array3_to_eigen(msg->velocity);
  reference.acceleration_ned = Eigen::Vector3d(
    sanitize_nan(msg->acceleration[0], 0.0),
    sanitize_nan(msg->acceleration[1], 0.0),
    sanitize_nan(msg->acceleration[2], 0.0));
  reference.yaw = sanitize_nan(msg->yaw, 0.0);
  reference.yaw_rate = sanitize_nan(msg->yawspeed, 0.0);
  latest_reference_ = reference;
}

void NmpcNode::publish_offboard_control_mode(uint64_t timestamp_us) const
{
  px4_msgs::msg::OffboardControlMode msg{};
  msg.timestamp = timestamp_us;
  msg.position = false;
  msg.velocity = false;
  msg.acceleration = false;
  msg.attitude = false;
  msg.body_rate = false;
  msg.thrust_and_torque = false;
  msg.direct_actuator = true;
  offboard_mode_pub_->publish(msg);
}

void NmpcNode::publish_actuator_motors(
  uint64_t timestamp_us,
  uint64_t timestamp_sample_us,
  const std::array<double, kInputDim> & throttles) const
{
  px4_msgs::msg::ActuatorMotors msg{};
  msg.timestamp = timestamp_us;
  msg.timestamp_sample = timestamp_sample_us;
  msg.reversible_flags = 0U;
  for (float & value : msg.control) {
    value = std::numeric_limits<float>::quiet_NaN();
  }
  for (int i = 0; i < kInputDim; ++i) {
    msg.control[i] = static_cast<float>(throttles[i]);
  }
  actuator_pub_->publish(msg);
}

void NmpcNode::publish_vehicle_thrust_setpoint(
  uint64_t timestamp_us,
  uint64_t timestamp_sample_us,
  const std::array<double, kInputDim> & throttles) const
{
  px4_msgs::msg::VehicleThrustSetpoint msg{};
  msg.timestamp = timestamp_us;
  msg.timestamp_sample = timestamp_sample_us;
  msg.xyz[0] = 0.0F;
  msg.xyz[1] = 0.0F;
  msg.xyz[2] = static_cast<float>(-collective_thrust_normalized(throttles));
  thrust_pub_->publish(msg);
}

void NmpcNode::publish_vehicle_command(uint16_t command, float param1, float param2)
{
  px4_msgs::msg::VehicleCommand msg{};
  msg.timestamp =
    latest_state_ ? latest_state_->timestamp_us : (this->now().nanoseconds() / 1000ULL);
  msg.param1 = param1;
  msg.param2 = param2;
  msg.command = command;
  msg.target_system = 1;
  msg.target_component = 1;
  msg.source_system = 1;
  msg.source_component = 1;
  msg.from_external = true;
  command_pub_->publish(msg);
}

void NmpcNode::control_loop()
{
  if (!latest_state_ || !latest_reference_) {
    return;
  }

  const auto & state = *latest_state_;
  const auto & reference = *latest_reference_;
  publish_offboard_control_mode(state.timestamp_us);

  if (offboard_setpoint_counter_ == 10U) {
    publish_vehicle_command(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_DO_SET_MODE, 1.0F, 6.0F);
    publish_vehicle_command(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0F);
  }

  const auto throttles = solver_.solve(state, reference);
  publish_actuator_motors(state.timestamp_us, state.timestamp_us, throttles);
  publish_vehicle_thrust_setpoint(state.timestamp_us, state.timestamp_us, throttles);

  if (offboard_setpoint_counter_ < 11U) {
    ++offboard_setpoint_counter_;
  }
}

}  // namespace px4nmpc
