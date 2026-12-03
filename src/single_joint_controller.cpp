// Copyright 2026 The hero_chassis_controller authors

#include "hero_chassis_controller/single_joint_controller.h"

#include <algorithm>
#include <cmath>
#include <exception>
#include <string>

#include <pluginlib/class_list_macros.hpp>

namespace hero_chassis_controller {
namespace {

bool getRequiredFiniteParameter(const ros::NodeHandle& node_handle,
                                const std::string& name, double* value) {
  if (!node_handle.getParam(name, *value)) {
    ROS_ERROR_STREAM("Required parameter '" << node_handle.getNamespace()
                                             << "/" << name
                                             << "' is not set");
    return false;
  }
  if (!std::isfinite(*value)) {
    ROS_ERROR_STREAM("Parameter '" << node_handle.getNamespace() << "/"
                                    << name << "' must be finite");
    return false;
  }
  return true;
}

bool getRequiredPositiveParameter(const ros::NodeHandle& node_handle,
                                  const std::string& name, double* value) {
  if (!getRequiredFiniteParameter(node_handle, name, value)) {
    return false;
  }
  if (*value <= 0.0) {
    ROS_ERROR_STREAM("Parameter '" << node_handle.getNamespace() << "/"
                                    << name
                                    << "' must be confirmed and greater than 0");
    return false;
  }
  return true;
}

}  // namespace

bool SingleJointController::init(
    hardware_interface::EffortJointInterface* effort_interface,
    ros::NodeHandle&,
    ros::NodeHandle& controller_node_handle) {
  if (effort_interface == nullptr) {
    ROS_ERROR("Single joint controller received a null effort interface");
    return false;
  }
  if (!loadParameters(controller_node_handle)) {
    return false;
  }

  try {
    joint_ = effort_interface->getHandle(joint_name_);
  }
  catch (const hardware_interface::HardwareInterfaceException& error) {
    ROS_ERROR_STREAM("Unable to get single-joint handle '" << joint_name_
                                                            << "': "
                                                            << error.what());
    return false;
  }

  ros::NodeHandle pid_node(controller_node_handle, "pid");
  if (!pid_.init(pid_node)) {
    ROS_ERROR("Failed to initialize the single-joint velocity PID");
    return false;
  }

  if (position_mode_) {
  ros::NodeHandle position_pid_node(controller_node_handle, "position_pid");
  if (!position_pid_.init(position_pid_node)) {
    ROS_ERROR("Failed to initialize the single-joint position PID");
    return false;
  }
  }

VelocityCommand initial_velocity_command;
command_buffer_.writeFromNonRT(initial_velocity_command);

PositionCommand initial_position_command;
position_command_buffer_.writeFromNonRT(initial_position_command);

if (position_mode_) {
  position_command_subscriber_ = controller_node_handle.subscribe(
      "position_command", 1,
      &SingleJointController::positionCommandCallback, this);
  ROS_INFO("Single joint controller started in position double-loop mode");
  } else {
  command_subscriber_ = controller_node_handle.subscribe(
      "command", 1, &SingleJointController::commandCallback, this);
  ROS_INFO("Single joint controller started in velocity-loop mode");
  }
  state_publisher_.reset(new realtime_tools::RealtimePublisher<
                         control_msgs::JointControllerState>(
      controller_node_handle, "state", 4));

  if (!allow_nonzero_effort_) {
    ROS_WARN("Single joint controller is interlocked: allow_nonzero_effort=false");
  }
  ROS_INFO_STREAM("Single joint controller initialized for '" << joint_name_
                                                               << "'");
  return true;
}

bool SingleJointController::loadParameters(
    const ros::NodeHandle& controller_node_handle) {
  if (!controller_node_handle.getParam("joint", joint_name_) ||
      joint_name_.empty()) {
    ROS_ERROR("A non-empty 'joint' parameter is required");
    return false;
  }

  std::string control_mode;
  controller_node_handle.param(
      "control_mode", control_mode, std::string("velocity"));

  if (control_mode == "velocity") {
    position_mode_ = false;
  } else if (control_mode == "position") {
    position_mode_ = true;
  } else {
    ROS_ERROR("control_mode must be 'velocity' or 'position'");
    return false;
  }

  double publish_rate = 0.0;
  if (!getRequiredPositiveParameter(controller_node_handle, "command_timeout",
                                    &command_timeout_) ||
      !getRequiredPositiveParameter(controller_node_handle, "publish_rate",
                                    &publish_rate) ||
      !getRequiredPositiveParameter(controller_node_handle,
                                    "maximum_velocity", &maximum_velocity_) ||
      !getRequiredPositiveParameter(controller_node_handle, "maximum_effort",
                                    &maximum_effort_) ||
      !getRequiredPositiveParameter(controller_node_handle,
                                    "maximum_acceleration",
                                    &maximum_acceleration_)) {
    return false;
  }
  publish_period_ = 1.0 / publish_rate;

  controller_node_handle.param("allow_nonzero_effort", allow_nonzero_effort_,
                               false);
  controller_node_handle.param("position_limits/enabled",
                               position_limits_enabled_, true);
  if (position_limits_enabled_) {
    if (!getRequiredFiniteParameter(controller_node_handle,
                                    "position_limits/lower",
                                    &position_lower_limit_) ||
        !getRequiredFiniteParameter(controller_node_handle,
                                    "position_limits/upper",
                                    &position_upper_limit_) ||
        !getRequiredFiniteParameter(controller_node_handle,
                                    "position_limits/margin",
                                    &position_limit_margin_)) {
      return false;
    }
    const double position_range =
        position_upper_limit_ - position_lower_limit_;
    if (position_range <= 0.0 || position_limit_margin_ < 0.0 ||
        2.0 * position_limit_margin_ >= position_range) {
      ROS_ERROR("Position limits must satisfy lower < upper and "
                "0 <= 2 * margin < upper - lower");
      return false;
    }
  }
  else {
    ROS_WARN("Joint position protection is explicitly disabled; use only for "
             "a confirmed continuous, mechanically safe test setup");
  }
  if (position_mode_) {
  if (!position_limits_enabled_) {
    ROS_ERROR("Position mode requires position_limits/enabled=true");
    return false;
  }

  if (!getRequiredPositiveParameter(controller_node_handle,
                                    "maximum_position_velocity",
                                    &maximum_position_velocity_) ||
      !getRequiredPositiveParameter(controller_node_handle,
                                    "position_tolerance",
                                    &position_tolerance_)) {
    return false;
  }

  if (maximum_position_velocity_ > maximum_velocity_) {
    ROS_ERROR("maximum_position_velocity must not exceed maximum_velocity");
    return false;
  }

  const double position_range =
      position_upper_limit_ - position_lower_limit_;

  if (position_tolerance_ >= 0.5 * position_range) {
    ROS_ERROR("position_tolerance is too large for the configured joint range");
    return false;
  }
}
  return true;
}

void SingleJointController::starting(const ros::Time& time) {
  VelocityCommand initial_command;
  command_buffer_.writeFromNonRT(initial_command);
  limited_target_velocity_ = 0.0;
  last_publish_time_ = time;
  pid_.reset();
  PositionCommand initial_position_command;
initial_position_command.position = joint_.getPosition();
position_command_buffer_.writeFromNonRT(initial_position_command);

if (position_mode_) {
  position_pid_.reset();
}
  joint_.setCommand(0.0);
}

void SingleJointController::update(
    const ros::Time& time, const ros::Duration& period) {
  const double period_seconds = period.toSec();

  if (!std::isfinite(period_seconds) || period_seconds <= 0.0) {
    joint_.setCommand(0.0);
    pid_.reset();
    if (position_mode_) {
      position_pid_.reset();
    }
    return;
  }

  const double measured_position = joint_.getPosition();
  const double measured_velocity = joint_.getVelocity();

  if (!std::isfinite(measured_position) ||
      !std::isfinite(measured_velocity)) {
    ROS_ERROR_THROTTLE(
        1.0, "Invalid joint feedback; commanding zero effort");

    limited_target_velocity_ = 0.0;
    joint_.setCommand(0.0);
    pid_.reset();

    if (position_mode_) {
      position_pid_.reset();
    }

    publishState(time, period, 0.0, measured_velocity, 0.0);
    return;
  }

  bool command_is_fresh = false;
  double command_value = 0.0;

  if (position_mode_) {
    const PositionCommand command =
        *position_command_buffer_.readFromRT();

    command_is_fresh =
        command.valid &&
        time >= command.received_at &&
        (time - command.received_at).toSec() <= command_timeout_;

    command_value = command.position;
  } else {
    const VelocityCommand command =
        *command_buffer_.readFromRT();

    command_is_fresh =
        command.valid &&
        time >= command.received_at &&
        (time - command.received_at).toSec() <= command_timeout_;

    command_value = command.velocity;
  }

  if (!allow_nonzero_effort_ || !command_is_fresh) {
    limited_target_velocity_ = 0.0;
    joint_.setCommand(0.0);
    pid_.reset();

    if (position_mode_) {
      position_pid_.reset();
    }

    publishState(time, period, 0.0, measured_velocity, 0.0);
    return;
  }

  double requested_velocity = 0.0;

  if (position_mode_) {
    const double lower_target =
        position_lower_limit_ + position_limit_margin_;
    const double upper_target =
        position_upper_limit_ - position_limit_margin_;

    if (command_value < lower_target ||
        command_value > upper_target) {
      ROS_ERROR_THROTTLE(
          1.0, "Position target outside safe range");

      limited_target_velocity_ = 0.0;
      joint_.setCommand(0.0);
      pid_.reset();
      position_pid_.reset();
      publishState(time, period, 0.0, measured_velocity, 0.0);
      return;
    }

    const double position_error =
        command_value - measured_position;

    if (std::abs(position_error) <= position_tolerance_) {
      requested_velocity = 0.0;
      position_pid_.reset();
    } else {
      requested_velocity =
          position_pid_.computeCommand(position_error, period);

      if (!std::isfinite(requested_velocity)) {
        ROS_ERROR_THROTTLE(
            1.0, "Invalid position PID output");

        limited_target_velocity_ = 0.0;
        joint_.setCommand(0.0);
        pid_.reset();
        position_pid_.reset();
        publishState(time, period, 0.0,
                     measured_velocity, 0.0);
        return;
      }

      requested_velocity =
          std::max(-maximum_position_velocity_,
                   std::min(maximum_position_velocity_,
                            requested_velocity));
    }
  } else {
    requested_velocity =
        std::max(-maximum_velocity_,
                 std::min(maximum_velocity_, command_value));
  }

  if (!positionCommandIsSafe(measured_position,
                             requested_velocity)) {
    ROS_ERROR_THROTTLE(
        1.0, "Position safety margin reached");

    limited_target_velocity_ = 0.0;
    joint_.setCommand(0.0);
    pid_.reset();

    if (position_mode_) {
      position_pid_.reset();
    }

    publishState(time, period, 0.0, measured_velocity, 0.0);
    return;
  }

  limited_target_velocity_ =
      moveToward(limited_target_velocity_,
                 requested_velocity,
                 maximum_acceleration_ * period_seconds);

  const double velocity_error =
      limited_target_velocity_ - measured_velocity;

  const double raw_effort =
      pid_.computeCommand(velocity_error, period);

  if (!std::isfinite(raw_effort)) {
    ROS_ERROR_THROTTLE(
        1.0, "Invalid velocity PID output");

    limited_target_velocity_ = 0.0;
    joint_.setCommand(0.0);
    pid_.reset();

    if (position_mode_) {
      position_pid_.reset();
    }

    publishState(time, period, 0.0, measured_velocity, 0.0);
    return;
  }

  const double effort_command =
      std::max(-maximum_effort_,
               std::min(maximum_effort_, raw_effort));

  joint_.setCommand(effort_command);

  publishState(time, period,
               limited_target_velocity_,
               measured_velocity,
               effort_command);
}

void SingleJointController::stopping(const ros::Time&) {
  VelocityCommand initial_command;
  command_buffer_.writeFromNonRT(initial_command);
  limited_target_velocity_ = 0.0;
  joint_.setCommand(0.0);
  pid_.reset();
  if (position_mode_) {
  position_pid_.reset();
}
}

bool SingleJointController::positionCommandIsSafe(
    double position, double target_velocity) const {
  if (!position_limits_enabled_) {
    return true;
  }
  const double lower_stop = position_lower_limit_ + position_limit_margin_;
  const double upper_stop = position_upper_limit_ - position_limit_margin_;
  if (position < position_lower_limit_ || position > position_upper_limit_) {
    return false;
  }
  if (position <= lower_stop && target_velocity < 0.0) {
    return false;
  }
  if (position >= upper_stop && target_velocity > 0.0) {
    return false;
  }
  return true;
}

void SingleJointController::commandCallback(
    const std_msgs::Float64ConstPtr& message) {
  if (!std::isfinite(message->data)) {
    ROS_WARN_THROTTLE(1.0, "Ignoring non-finite single-joint command");
    return;
  }
  VelocityCommand command;
  command.velocity = message->data;
  command.received_at = ros::Time::now();
  command.valid = true;
  command_buffer_.writeFromNonRT(command);
}

void SingleJointController::positionCommandCallback(
    const std_msgs::Float64ConstPtr& message) {
  if (!std::isfinite(message->data)) {
    ROS_WARN_THROTTLE(1.0, "Ignoring non-finite position command");
    return;
  }

  const double lower_target =
      position_lower_limit_ + position_limit_margin_;
  const double upper_target =
      position_upper_limit_ - position_limit_margin_;

  if (message->data < lower_target || message->data > upper_target) {
    ROS_WARN_THROTTLE(
        1.0,
        "Position target is outside the configured safe range");
    return;
  }

  PositionCommand command;
  command.position = message->data;
  command.received_at = ros::Time::now();
  command.valid = true;
  position_command_buffer_.writeFromNonRT(command);
}

void SingleJointController::publishState(
    const ros::Time& time, const ros::Duration& period,
    double target_velocity, double measured_velocity,
    double effort_command) {
  if (time < last_publish_time_) {
    last_publish_time_ = time;
  }
  if ((time - last_publish_time_).toSec() < publish_period_ ||
      !state_publisher_->trylock()) {
    return;
  }

  double p = 0.0;
  double i = 0.0;
  double d = 0.0;
  double i_max = 0.0;
  double i_min = 0.0;
  bool antiwindup = false;
  pid_.getGains(p, i, d, i_max, i_min, antiwindup);

  auto& message = state_publisher_->msg_;
  message.header.stamp = time;
  message.header.frame_id = joint_name_;
  message.set_point = target_velocity;
  message.process_value = measured_velocity;
  message.process_value_dot = 0.0;
  message.error = target_velocity - measured_velocity;
  message.time_step = period.toSec();
  message.command = effort_command;
  message.p = p;
  message.i = i;
  message.d = d;
  message.i_clamp = std::max(std::abs(i_max), std::abs(i_min));
  message.antiwindup = antiwindup;
  state_publisher_->unlockAndPublish();
  last_publish_time_ = time;
}

double SingleJointController::moveToward(double current, double target,
                                         double maximum_change) {
  if (target > current) {
    return std::min(target, current + maximum_change);
  }
  return std::max(target, current - maximum_change);
}

}  // namespace hero_chassis_controller

PLUGINLIB_EXPORT_CLASS(hero_chassis_controller::SingleJointController,
                       controller_interface::ControllerBase)
