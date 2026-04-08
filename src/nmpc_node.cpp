#include "px4nmpc/nmpc_node.hpp"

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

uint64_t duration_to_us(const builtin_interfaces::msg::Duration & duration)
{
  const int64_t total_ns =
    static_cast<int64_t>(duration.sec) * 1000000000LL + static_cast<int64_t>(duration.nanosec);
  return total_ns <= 0 ? 0ULL : static_cast<uint64_t>(total_ns / 1000LL);
}

uint64_t stamp_to_us(const builtin_interfaces::msg::Time & stamp)
{
  const int64_t total_ns =
    static_cast<int64_t>(stamp.sec) * 1000000000LL + static_cast<int64_t>(stamp.nanosec);
  return total_ns <= 0 ? 0ULL : static_cast<uint64_t>(total_ns / 1000LL);
}

TrajectoryReferencePoint make_hover_reference_from_state(
  const NmpcState & state,
  double target_z_ned,
  const ControllerParams & params)
{
  TrajectoryReferencePoint reference;
  reference.timestamp_us = state.timestamp_us;
  reference.position_ned = state.position_ned;
  reference.position_ned.z() = target_z_ned;
  reference.velocity_ned.setZero();
  reference.acceleration_ned.setZero();
  reference.q_body_to_ned = state.q_body_to_ned;
  reference.body_rates_frd.setZero();
  reference.u_ref.fill(hover_motor_thrust_n(params));
  return reference;
}

TrajectoryReferenceHorizon make_constant_reference_horizon(
  const TrajectoryReferencePoint & reference_point,
  const ControllerParams & params)
{
  TrajectoryReferenceHorizon horizon;
  horizon.timestamp_us = reference_point.timestamp_us;
  horizon.dt = params.prediction_horizon_s / static_cast<double>(params.steps);
  horizon.points.resize(static_cast<size_t>(params.steps + 1), reference_point);
  for (size_t i = 0; i < horizon.points.size(); ++i) {
    horizon.points[i].timestamp_us =
      reference_point.timestamp_us + static_cast<uint64_t>(std::llround(i * horizon.dt * 1.0e6));
  }
  return horizon;
}

const char * phase_name(px4nmpc::NmpcNode::FlightPhase phase)
{
  using FlightPhase = px4nmpc::NmpcNode::FlightPhase;
  switch (phase) {
    case FlightPhase::WAIT_FOR_ODOM:
      return "WAIT_FOR_ODOM";
    case FlightPhase::REQUEST_OFFBOARD:
      return "REQUEST_OFFBOARD";
    case FlightPhase::WAIT_FOR_MANUAL_ARM:
      return "WAIT_FOR_MANUAL_ARM";
    case FlightPhase::TAKEOFF:
      return "TAKEOFF";
    case FlightPhase::WAIT_FOR_TRAJECTORY:
      return "WAIT_FOR_TRAJECTORY";
    case FlightPhase::TRACK_TRAJECTORY:
      return "TRACK_TRAJECTORY";
    default:
      return "UNKNOWN";
  }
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
  vehicle_status_sub_ = create_subscription<px4_msgs::msg::VehicleStatus>(
    "/fmu/out/vehicle_status_v1", qos,
    std::bind(&NmpcNode::vehicle_status_callback, this, std::placeholders::_1));

  ref_sub_ = create_subscription<px4nmpc::msg::ReferenceTrajectory>(
    "reference/trajectory", 10,
    std::bind(&NmpcNode::reference_callback, this, std::placeholders::_1));

  offboard_mode_pub_ = create_publisher<px4_msgs::msg::OffboardControlMode>(
    "/fmu/in/offboard_control_mode", 10);
  actuator_pub_ = create_publisher<px4_msgs::msg::ActuatorMotors>("/fmu/in/actuator_motors", 10);
  thrust_pub_ = create_publisher<px4_msgs::msg::VehicleThrustSetpoint>(
    "/fmu/in/vehicle_thrust_setpoint", 10);
  command_pub_ = create_publisher<px4_msgs::msg::VehicleCommand>("/fmu/in/vehicle_command", 10);
  planner_start_pub_ = create_publisher<std_msgs::msg::Bool>(
    "planner/start", rclcpp::QoS(1).reliable().transient_local());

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
  takeoff_height_m_ = declare_parameter<double>("mission.takeoff_height_m", takeoff_height_m_);
  takeoff_position_tolerance_m_ = declare_parameter<double>(
    "mission.takeoff_position_tolerance_m", takeoff_position_tolerance_m_);
  takeoff_velocity_tolerance_m_ = declare_parameter<double>(
    "mission.takeoff_velocity_tolerance_m", takeoff_velocity_tolerance_m_);
  trajectory_timeout_s_ = declare_parameter<double>(
    "mission.trajectory_timeout_s", trajectory_timeout_s_);

  params.mass_kg = declare_parameter<double>("vehicle.mass_kg", params.mass_kg);
  params.gravity = declare_parameter<double>("vehicle.gravity", params.gravity);
  params.arm_length_m = declare_parameter<double>("vehicle.arm_length_m", params.arm_length_m);
  params.inertia_xx = declare_parameter<double>("vehicle.inertia.xx", params.inertia_xx);
  params.inertia_yy = declare_parameter<double>("vehicle.inertia.yy", params.inertia_yy);
  params.inertia_zz = declare_parameter<double>("vehicle.inertia.zz", params.inertia_zz);
  params.yaw_moment_coeff = declare_parameter<double>(
    "vehicle.yaw_moment_coeff", params.yaw_moment_coeff);

  params.max_total_thrust_n = declare_parameter<double>(
    "motors.max_total_thrust_n", params.max_total_thrust_n);
  params.thrust_model_factor = declare_parameter<double>(
    "motors.thrust_model_factor", params.thrust_model_factor);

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

void NmpcNode::vehicle_status_callback(const px4_msgs::msg::VehicleStatus::SharedPtr msg)
{
  latest_vehicle_status_ = *msg;
}

void NmpcNode::reference_callback(const px4nmpc::msg::ReferenceTrajectory::SharedPtr msg)
{
  TrajectoryReferenceHorizon horizon;
  horizon.timestamp_us = stamp_to_us(msg->header.stamp);
  if (horizon.timestamp_us == 0ULL) {
    horizon.timestamp_us = current_timestamp_us();
  }
  horizon.dt = static_cast<double>(msg->dt);
  horizon.points.reserve(msg->points.size());

  for (const auto & point_msg : msg->points) {
    TrajectoryReferencePoint point;
    point.timestamp_us = horizon.timestamp_us + duration_to_us(point_msg.time_from_start);
    point.position_ned = Eigen::Vector3d(
      point_msg.position_ned.x,
      point_msg.position_ned.y,
      point_msg.position_ned.z);
    point.velocity_ned = Eigen::Vector3d(
      point_msg.velocity_ned.x,
      point_msg.velocity_ned.y,
      point_msg.velocity_ned.z);
    point.acceleration_ned = Eigen::Vector3d(
      point_msg.acceleration_ned.x,
      point_msg.acceleration_ned.y,
      point_msg.acceleration_ned.z);
    point.q_body_to_ned = Eigen::Quaterniond(
      sanitize_nan(point_msg.q_body_to_ned.w, 1.0),
      sanitize_nan(point_msg.q_body_to_ned.x, 0.0),
      sanitize_nan(point_msg.q_body_to_ned.y, 0.0),
      sanitize_nan(point_msg.q_body_to_ned.z, 0.0)).normalized();
    point.body_rates_frd = Eigen::Vector3d(
      point_msg.body_rates_frd.x,
      point_msg.body_rates_frd.y,
      point_msg.body_rates_frd.z);
    for (int i = 0; i < kInputDim; ++i) {
      point.u_ref[static_cast<size_t>(i)] =
        static_cast<double>(point_msg.u_ref[static_cast<size_t>(i)]);
    }
    horizon.points.push_back(point);
  }

  latest_reference_horizon_ = std::move(horizon);
  last_reference_received_time_ = this->now();
}

bool NmpcNode::has_required_state() const
{
  return latest_state_.has_value() && latest_vehicle_status_.has_value();
}

bool NmpcNode::is_offboard_active() const
{
  return latest_vehicle_status_ &&
         latest_vehicle_status_->nav_state ==
         px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_OFFBOARD;
}

bool NmpcNode::is_armed() const
{
  return latest_vehicle_status_ &&
         latest_vehicle_status_->arming_state == px4_msgs::msg::VehicleStatus::ARMING_STATE_ARMED;
}

bool NmpcNode::has_fresh_horizon() const
{
  if (!latest_reference_horizon_) {
    return false;
  }

  if (trajectory_timeout_s_ <= 0.0) {
    return true;
  }

  return (this->now() - last_reference_received_time_).seconds() <= trajectory_timeout_s_;
}

bool NmpcNode::horizon_matches_solver_shape(const TrajectoryReferenceHorizon & horizon) const
{
  return horizon.points.size() == static_cast<size_t>(params_.steps + 1);
}

uint64_t NmpcNode::current_timestamp_us() const
{
  return latest_state_ ? latest_state_->timestamp_us : (this->now().nanoseconds() / 1000ULL);
}

void NmpcNode::set_phase(FlightPhase new_phase)
{
  if (phase_ == new_phase) {
    return;
  }

  RCLCPP_INFO(
    get_logger(), "Flight phase transition: %s -> %s",
    phase_name(phase_), phase_name(new_phase));
  phase_ = new_phase;

  if (phase_ == FlightPhase::WAIT_FOR_TRAJECTORY) {
    planner_start_sent_ = false;
  }
}

void NmpcNode::initialize_takeoff_reference(const NmpcState & state)
{
  hover_reference_ = make_hover_reference_from_state(
    state, state.position_ned.z() - takeoff_height_m_, params_);
}

void NmpcNode::initialize_hover_reference(const NmpcState & state)
{
  hover_reference_ = make_hover_reference_from_state(state, state.position_ned.z(), params_);
}

void NmpcNode::publish_planner_start() const
{
  std_msgs::msg::Bool msg{};
  msg.data = true;
  planner_start_pub_->publish(msg);
}

void NmpcNode::publish_tracking_command(
  const NmpcState & state,
  const TrajectoryReferencePoint & reference_point)
{
  publish_tracking_command(state, make_constant_reference_horizon(reference_point, params_));
}

void NmpcNode::publish_tracking_command(
  const NmpcState & state,
  const TrajectoryReferenceHorizon & reference_horizon)
{
  const auto motor_thrusts_n = solver_.solve(state, reference_horizon);
  publish_actuator_motors(state.timestamp_us, state.timestamp_us, motor_thrusts_n);
  publish_vehicle_thrust_setpoint(state.timestamp_us, state.timestamp_us, motor_thrusts_n);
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
  const std::array<double, kInputDim> & motor_thrusts_n) const
{
  px4_msgs::msg::ActuatorMotors msg{};
  msg.timestamp = timestamp_us;
  msg.timestamp_sample = timestamp_sample_us;
  msg.reversible_flags = 0U;
  const auto throttles = motor_thrusts_to_throttles(motor_thrusts_n, params_);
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
  const std::array<double, kInputDim> & motor_thrusts_n) const
{
  px4_msgs::msg::VehicleThrustSetpoint msg{};
  msg.timestamp = timestamp_us;
  msg.timestamp_sample = timestamp_sample_us;
  msg.xyz[0] = 0.0F;
  msg.xyz[1] = 0.0F;
  msg.xyz[2] = static_cast<float>(
    -collective_thrust_normalized_from_motor_thrusts(motor_thrusts_n, params_));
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
  if (!has_required_state()) {
    return;
  }

  const auto & state = *latest_state_;
  publish_offboard_control_mode(state.timestamp_us);

  if (is_offboard_active()) {
    offboard_was_active_ = true;
  }
  if (offboard_was_active_ && !is_offboard_active()) {
    RCLCPP_ERROR(get_logger(), "Vehicle left offboard mode, shutting down node");
    rclcpp::shutdown();
    return;
  }

  switch (phase_) {
    case FlightPhase::WAIT_FOR_ODOM:
      initialize_hover_reference(state);
      set_phase(FlightPhase::REQUEST_OFFBOARD);
      break;

    case FlightPhase::REQUEST_OFFBOARD:
      if (is_offboard_active()) {
        set_phase(FlightPhase::WAIT_FOR_MANUAL_ARM);
      } else if (
        last_offboard_request_time_.nanoseconds() == 0 ||
        (this->now() - last_offboard_request_time_).seconds() >= 1.0)
      {
        publish_vehicle_command(
          px4_msgs::msg::VehicleCommand::VEHICLE_CMD_DO_SET_MODE, 1.0F, 6.0F);
        last_offboard_request_time_ = this->now();
      }
      publish_actuator_motors(
        state.timestamp_us, state.timestamp_us, {0.0, 0.0, 0.0, 0.0});
      publish_vehicle_thrust_setpoint(
        state.timestamp_us, state.timestamp_us, {0.0, 0.0, 0.0, 0.0});
      break;

    case FlightPhase::WAIT_FOR_MANUAL_ARM:
      publish_actuator_motors(
        state.timestamp_us, state.timestamp_us, {0.0, 0.0, 0.0, 0.0});
      publish_vehicle_thrust_setpoint(
        state.timestamp_us, state.timestamp_us, {0.0, 0.0, 0.0, 0.0});
      if (is_armed()) {
        initialize_takeoff_reference(state);
        set_phase(FlightPhase::TAKEOFF);
      }
      break;

    case FlightPhase::TAKEOFF:
      {
        publish_tracking_command(state, hover_reference_);
        const double position_error_m =
          std::abs(state.position_ned.z() - hover_reference_.position_ned.z());
        const double vertical_speed_m_s = std::abs(state.velocity_ned.z());
        if (
          position_error_m <= takeoff_position_tolerance_m_ &&
          vertical_speed_m_s <= takeoff_velocity_tolerance_m_)
        {
          initialize_hover_reference(state);
          set_phase(FlightPhase::WAIT_FOR_TRAJECTORY);
        }
        break;
      }

    case FlightPhase::WAIT_FOR_TRAJECTORY:
      if (!planner_start_sent_) {
        publish_planner_start();
        planner_start_sent_ = true;
      }
      publish_tracking_command(state, hover_reference_);
      if (has_fresh_horizon() &&
        latest_reference_horizon_ &&
        horizon_matches_solver_shape(*latest_reference_horizon_))
      {
        set_phase(FlightPhase::TRACK_TRAJECTORY);
      }
      break;

    case FlightPhase::TRACK_TRAJECTORY:
      if (
        !has_fresh_horizon() ||
        !latest_reference_horizon_ ||
        !horizon_matches_solver_shape(*latest_reference_horizon_))
      {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 2000,
          "Trajectory timed out, returning to hover and waiting for planner");
        initialize_hover_reference(state);
        set_phase(FlightPhase::WAIT_FOR_TRAJECTORY);
        publish_tracking_command(state, hover_reference_);
      } else {
        publish_tracking_command(state, *latest_reference_horizon_);
      }
      break;
  }
}

}  // namespace px4nmpc
