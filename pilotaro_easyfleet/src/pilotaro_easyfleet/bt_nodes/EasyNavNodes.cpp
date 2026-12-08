//  Copyright 2026 Juan S. Cely G.
//  Copyright 2026 Intelligent Robotics Lab, Universidad Rey Juan Carlos

//  Licensed under the Apache License, Version 2.0 (the "License");
//  you may not use this file except in compliance with the License.
//  You may obtain a copy of the License at

//      https://www.apache.org/licenses/LICENSE-2.0

//  Unless required by applicable law or agreed to in writing, software
//  distributed under the License is distributed on an "AS IS" BASIS,
//  WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
//  See the License for the specific language governing permissions and
//  limitations under the License.

#include "pilotaro_easyfleet/bt_nodes/EasyNavNodes.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <string>

#include "behaviortree_cpp/bt_factory.h"

namespace pilotaro_easyfleet
{

namespace
{

using State = easynav::GoalManagerClient::State;

DroneLink::SharedPtr get_drone(const BT::NodeConfig & config, const std::string & name)
{
  DroneLink::SharedPtr drone;
  if (!config.blackboard->get("drone", drone) || !drone) {
    throw BT::RuntimeError(name + ": missing 'drone' entry on the blackboard");
  }
  return drone;
}

double yaw_of(const geometry_msgs::msg::Quaternion & q)
{
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

}  // namespace

EasyNavTransit::EasyNavTransit(const std::string & name, const BT::NodeConfig & config)
: BT::StatefulActionNode(name, config), drone_(get_drone(config, name)),
  cmd_vel_stamp_(0, 0, RCL_ROS_TIME), start_(0, 0, RCL_ROS_TIME)
{
  auto node = drone_->node();
  // The client talks to the GoalManager of EasyNav on the relative topic easynav_control, so
  // EasyNav has to run in the robot namespace, like the internal node of the capability.
  gm_client_ = easynav::GoalManagerClient::make_shared(node);
  twist_pub_ = node->create_publisher<geometry_msgs::msg::Twist>("offboard/twist", 10);
  cmd_vel_sub_ = node->create_subscription<geometry_msgs::msg::Twist>(
    getInput<std::string>("cmd_vel_topic").value_or("cmd_vel"), rclcpp::QoS(10),
    [this](geometry_msgs::msg::Twist::ConstSharedPtr msg) {
      cmd_vel_ = *msg;
      cmd_vel_stamp_ = drone_->now();
    });
}

BT::PortsList
EasyNavTransit::providedPorts()
{
  return {
    BT::InputPort<geometry_msgs::msg::PoseStamped>("goal", "target, only its xy is used"),
    BT::InputPort<double>("altitude", "absolute z held during the transit [m]"),
    BT::InputPort<std::string>(
      "frame_id", "", "map frame of EasyNav; empty: the frame of the odometry"),
    BT::InputPort<std::string>("cmd_vel_topic", "cmd_vel", "velocity output of EasyNav"),
    BT::InputPort<double>("cmd_vel_timeout", 0.5, "older cmd_vel means stop [s]"),
    BT::InputPort<double>("altitude_gain", 1.0, "vertical velocity per metre of error [1/s]"),
    BT::InputPort<double>("max_vertical_speed", 1.0, "[m/s]"),
    BT::InputPort<double>("response_timeout", 10.0, "seconds for EasyNav to take the goal"),
    BT::InputPort<double>("timeout", 600.0, "seconds"),
  };
}

BT::NodeStatus
EasyNavTransit::onStart()
{
  const auto goal = getInput<geometry_msgs::msg::PoseStamped>("goal");
  const auto altitude = getInput<double>("altitude");
  if (!goal || !altitude || !drone_->odometry()) {
    RCLCPP_ERROR(drone_->node()->get_logger(), "EasyNavTransit: no goal, altitude or odometry");
    return BT::NodeStatus::FAILURE;
  }
  target_ = goal.value();
  const auto frame_id = getInput<std::string>("frame_id").value_or("");
  target_.header.frame_id = frame_id.empty() ? drone_->odometry()->header.frame_id : frame_id;
  target_.header.stamp = drone_->now();
  target_.pose.position.z = altitude.value();
  altitude_ = altitude.value();

  // A client left in a final state ignores new goals
  switch (gm_client_->get_state()) {
    case State::NAVIGATION_FINISHED:
    case State::NAVIGATION_REJECTED:
    case State::NAVIGATION_FAILED:
    case State::NAVIGATION_CANCELLED:
    case State::ERROR:
      gm_client_->reset();
      break;
    default:
      break;
  }
  goal_sent_ = false;
  start_ = drone_->now();
  offboard_future_.reset();
  publish_twist();
  return BT::NodeStatus::RUNNING;
}

BT::NodeStatus
EasyNavTransit::onRunning()
{
  publish_twist();
  const double elapsed = (drone_->now() - start_).seconds();

  if (drone_->mode() != "OFFBOARD") {
    // The autopilot only accepts offboard once it has received a setpoint
    const auto client = drone_->trigger("offboard");
    if (!offboard_future_ && elapsed > 0.3 && client->service_is_ready()) {
      offboard_future_ = client->async_send_request(
        std::make_shared<DroneLink::Trigger::Request>()).future.share();
    }
    const bool answered = offboard_future_ &&
      offboard_future_->wait_for(std::chrono::seconds(0)) == std::future_status::ready;
    if (answered && !offboard_future_->get()->success) {
      RCLCPP_ERROR(
        drone_->node()->get_logger(), "EasyNavTransit: %s",
        offboard_future_->get()->message.c_str());
      return BT::NodeStatus::FAILURE;
    }
  }

  const double response_timeout = getInput<double>("response_timeout").value_or(10.0);
  if (!goal_sent_) {
    // A goal published before the GoalManager subscription is matched would be lost
    if (gm_client_->is_connected()) {
      gm_client_->send_goal(target_);
      goal_sent_ = true;
      start_ = drone_->now();
    } else if (elapsed > response_timeout) {
      RCLCPP_ERROR(
        drone_->node()->get_logger(),
        "EasyNavTransit: EasyNav is not running in this namespace (no easynav_control)");
      return BT::NodeStatus::FAILURE;
    }
    return BT::NodeStatus::RUNNING;
  }

  switch (gm_client_->get_state()) {
    case State::IDLE:
    case State::SENT_GOAL:
    case State::SENT_PREEMPT:
      if (elapsed > response_timeout) {
        RCLCPP_ERROR(
          drone_->node()->get_logger(), "EasyNavTransit: no answer from EasyNav after %.1f s",
          response_timeout);
        return BT::NodeStatus::FAILURE;
      }
      return BT::NodeStatus::RUNNING;
    case State::ACCEPTED_AND_NAVIGATING:
      if (elapsed > getInput<double>("timeout").value_or(600.0)) {
        RCLCPP_WARN(drone_->node()->get_logger(), "EasyNavTransit: timeout");
        gm_client_->cancel();
        return BT::NodeStatus::FAILURE;
      }
      return BT::NodeStatus::RUNNING;
    case State::NAVIGATION_FINISHED:
      return BT::NodeStatus::SUCCESS;
    default:
      RCLCPP_ERROR(
        drone_->node()->get_logger(), "EasyNavTransit: EasyNav ended the goal: %s",
        gm_client_->get_result().status_message.c_str());
      return BT::NodeStatus::FAILURE;
  }
}

void
EasyNavTransit::onHalted()
{
  const auto state = gm_client_->get_state();
  if (goal_sent_ && (state == State::SENT_GOAL || state == State::SENT_PREEMPT ||
    state == State::ACCEPTED_AND_NAVIGATING))
  {
    gm_client_->cancel();
  }
  // Without setpoints pilotaro falls back to LOITER after offboard_timeout
  twist_pub_->publish(geometry_msgs::msg::Twist());
}

void
EasyNavTransit::publish_twist()
{
  geometry_msgs::msg::Twist cmd;
  const double timeout = getInput<double>("cmd_vel_timeout").value_or(0.5);
  if ((drone_->now() - cmd_vel_stamp_).seconds() < timeout) {
    cmd = cmd_vel_;
  }

  const auto & pose = drone_->odometry()->pose.pose;
  const double yaw = yaw_of(pose.orientation);
  const double max_vz = getInput<double>("max_vertical_speed").value_or(1.0);
  const double vz = getInput<double>("altitude_gain").value_or(1.0) *
    (altitude_ - pose.position.z);

  geometry_msgs::msg::Twist setpoint;
  setpoint.linear.x = cmd.linear.x * std::cos(yaw) - cmd.linear.y * std::sin(yaw);
  setpoint.linear.y = cmd.linear.x * std::sin(yaw) + cmd.linear.y * std::cos(yaw);
  setpoint.linear.z = std::clamp(vz, -max_vz, max_vz);
  setpoint.angular.z = cmd.angular.z;
  twist_pub_->publish(setpoint);
}

}  // namespace pilotaro_easyfleet

BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<pilotaro_easyfleet::EasyNavTransit>("EasyNavTransit");
}
