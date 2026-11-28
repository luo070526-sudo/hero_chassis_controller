// Copyright 2026 The hero_chassis_controller authors

#ifndef HERO_CHASSIS_CONTROLLER_SINGLE_JOINT_CONTROLLER_H_
#define HERO_CHASSIS_CONTROLLER_SINGLE_JOINT_CONTROLLER_H_

#include <memory>
#include <string>

#include <control_msgs/JointControllerState.h>
#include <control_toolbox/pid.h>
#include <controller_interface/controller.h>
#include <hardware_interface/joint_command_interface.h>
#include <realtime_tools/realtime_buffer.h>
#include <realtime_tools/realtime_publisher.h>
#include <ros/ros.h>
#include <std_msgs/Float64.h>

namespace hero_chassis_controller {

class SingleJointController
    : public controller_interface::Controller<
          hardware_interface::EffortJointInterface> {
 public:
  SingleJointController() = default;

  bool init(hardware_interface::EffortJointInterface* effort_interface,
            ros::NodeHandle& root_node_handle,
            ros::NodeHandle& controller_node_handle) override;
  void starting(const ros::Time& time) override;
  void update(const ros::Time& time, const ros::Duration& period) override;
  void stopping(const ros::Time& time) override;

 private:
  struct VelocityCommand {
    double velocity{0.0};
    ros::Time received_at;
    bool valid{false};
  };
  struct PositionCommand {
  double position{0.0};
  ros::Time received_at;
  bool valid{false};
};

  bool loadParameters(const ros::NodeHandle& controller_node_handle);
  bool positionCommandIsSafe(double position, double target_velocity) const;
  void commandCallback(const std_msgs::Float64ConstPtr& message);
  void positionCommandCallback(const std_msgs::Float64ConstPtr& message);
  void publishState(const ros::Time& time, const ros::Duration& period,
                    double target_velocity, double measured_velocity,
                    double effort_command);
  static double moveToward(double current, double target,
                           double maximum_change);

  hardware_interface::JointHandle joint_;
  control_toolbox::Pid position_pid_;
  control_toolbox::Pid pid_;

  ros::Subscriber position_command_subscriber_;
  ros::Subscriber command_subscriber_;

  realtime_tools::RealtimeBuffer<PositionCommand> position_command_buffer_; 
  realtime_tools::RealtimeBuffer<VelocityCommand> command_buffer_;
  std::unique_ptr<realtime_tools::RealtimePublisher<
      control_msgs::JointControllerState>>
      state_publisher_;

  std::string joint_name_;
  double command_timeout_{0.0};
  double publish_period_{0.0};
  double maximum_velocity_{0.0};
  double maximum_effort_{0.0};
  double maximum_acceleration_{0.0};
  bool allow_nonzero_effort_{false};
  bool position_limits_enabled_{true};
  double position_lower_limit_{0.0};
  double position_upper_limit_{0.0};
  double position_limit_margin_{0.0};
  bool position_mode_{false};
  double position_tolerance_{0.0};
  double maximum_position_velocity_{0.0};

  double limited_target_velocity_{0.0};
  ros::Time last_publish_time_;
};

}  // namespace hero_chassis_controller

#endif  // HERO_CHASSIS_CONTROLLER_SINGLE_JOINT_CONTROLLER_H_
