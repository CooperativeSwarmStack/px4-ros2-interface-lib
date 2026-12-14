/****************************************************************************
 * Copyright (c) 2023 PX4 Development Team.
 * SPDX-License-Identifier: BSD-3-Clause
 ****************************************************************************/
#pragma once

#include <px4_ros2/components/mode.hpp>
#include <px4_ros2/control/setpoint_types/experimental/trajectory.hpp>

#include <rclcpp/rclcpp.hpp>

#include <Eigen/Eigen>

using namespace std::chrono_literals; // NOLINT

static const std::string kName = "Swarm";

class SwarmMode : public px4_ros2::ModeBase
{
public:
  explicit SwarmMode(rclcpp::Node & node)
  : ModeBase(node, Settings{kName}.preventArming(true).activateEvenWhileDisarmed(true))
  {
    modeRequirements().local_position = true;
    modeRequirements().global_position = true;
    modeRequirements().prevent_arming = true;

    _trajectory_setpoint = std::make_shared<px4_ros2::TrajectorySetpointType>(*this);

    _sub = node.create_subscription<px4_msgs::msg::TrajectorySetpoint>(
      "control/accel_setpoint", rclcpp::SensorDataQoS(),
      [this](const px4_msgs::msg::TrajectorySetpoint::SharedPtr msg) {
        _last_msg = *msg;
        _last_rx_time = this->node().now();
        _has_msg = true;
      });
  }

  void onActivate() override {_has_msg = false;}

  void onDeactivate() override {}

  void updateSetpoint(float dt_s) override
  {
    (void)dt_s;

    if (!_has_msg || (node().now() - _last_rx_time).seconds() > 0.2) {
      completed(px4_ros2::Result::ModeFailureOther);
      return;
    }

    px4_ros2::TrajectorySetpoint sp;
    sp.withAcceleration(Eigen::Vector3f{
      _last_msg.acceleration[0],
      _last_msg.acceleration[1],
      _last_msg.acceleration[2]});
    sp.withYaw(_last_msg.yaw);

    _trajectory_setpoint->update(sp);
  }

private:
  
  std::shared_ptr<px4_ros2::TrajectorySetpointType> _trajectory_setpoint;
  rclcpp::Subscription<px4_msgs::msg::TrajectorySetpoint>::SharedPtr _sub;
  px4_msgs::msg::TrajectorySetpoint _last_msg{};
  rclcpp::Time _last_rx_time{0, 0, RCL_ROS_TIME};
  bool _has_msg{false};
};
