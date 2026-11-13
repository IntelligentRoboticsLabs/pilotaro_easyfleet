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

#include "pilotaro_easyfleet/DroneCapabilities.hpp"

#include <cmath>
#include <string>
#include <vector>

#include "nlohmann/json.hpp"
#include "sensor_msgs/msg/nav_sat_fix.hpp"

namespace pilotaro_easyfleet
{

namespace
{

std::optional<std::string> goal_id_of(const std::string & parameters_json)
{
  if (parameters_json.empty()) {
    return std::nullopt;
  }
  try {
    const auto json = nlohmann::json::parse(parameters_json);
    if (json.contains("goal_id") && json["goal_id"].is_string()) {
      return json["goal_id"].get<std::string>();
    }
  } catch (const nlohmann::json::parse_error &) {
  }
  return std::nullopt;
}

template<typename T>
std::optional<T> blackboard_value(const BT::Blackboard & blackboard, const std::string & key)
{
  T value;
  if (blackboard.get(key, value)) {
    return value;
  }
  return std::nullopt;
}

}  // namespace

// flight

FlightActionServer::FlightActionServer(
  rclcpp_lifecycle::LifecycleNode & node, const std::string & action_name)
: BtActionServer(node, action_name)
{
  const auto commands = node.declare_parameter(
    action_name + ".commands", std::vector<std::string>());
  for (const auto & command : commands) {
    trees_[command] = tree_path(
      node.declare_parameter(action_name + ".trees." + command, std::string()));
  }
}

std::string
FlightActionServer::tree_for(const Goal & goal) const
{
  const auto it = trees_.find(goal.command);
  return it == trees_.end() ? "" : it->second;
}

void
FlightActionServer::fill_feedback(const BT::Blackboard &, Feedback & feedback)
{
  feedback.mode = drone_->mode();
}

void
FlightActionServer::fill_result(const BT::Blackboard &, Result & result)
{
  result.mode = drone_->mode();
}

// navigation

NavigationActionServer::NavigationActionServer(
  rclcpp_lifecycle::LifecycleNode & node, const std::string & action_name)
: BtActionServer(node, action_name)
{
  tree_ = tree_path(node.declare_parameter(action_name + ".tree", std::string()));
  cruise_altitude_ = node.declare_parameter(action_name + ".cruise_altitude", 10.0);

  const auto ids = node.declare_parameter(
    action_name + ".waypoint_ids", std::vector<std::string>());
  for (const auto & id : ids) {
    const std::string prefix = action_name + ".waypoints." + id + ".";
    geometry_msgs::msg::PoseStamped pose;
    pose.header.frame_id = node.declare_parameter(prefix + "frame_id", std::string("odom"));
    pose.pose.position.x = node.declare_parameter(prefix + "x", 0.0);
    pose.pose.position.y = node.declare_parameter(prefix + "y", 0.0);
    pose.pose.position.z = node.declare_parameter(prefix + "z", 0.0);
    const double yaw = node.declare_parameter(prefix + "yaw", 0.0);
    pose.pose.orientation.z = std::sin(yaw / 2.0);
    pose.pose.orientation.w = std::cos(yaw / 2.0);
    waypoints_[id] = pose;
  }
}

std::optional<geometry_msgs::msg::PoseStamped>
NavigationActionServer::resolve(const Goal & goal) const
{
  if (const auto id = goal_id_of(goal.parameters_json)) {
    const auto it = waypoints_.find(*id);
    if (it == waypoints_.end()) {
      return std::nullopt;
    }
    return it->second;
  }
  if (!goal.target_pose.header.frame_id.empty()) {
    return goal.target_pose;
  }
  return std::nullopt;
}

std::string
NavigationActionServer::tree_for(const Goal & goal) const
{
  return resolve(goal) ? tree_ : "";
}

void
NavigationActionServer::fill_blackboard(const Goal & goal, BT::Blackboard & blackboard)
{
  blackboard.set("goal", resolve(goal).value());
  blackboard.set("cruise_altitude", cruise_altitude_);
}

void
NavigationActionServer::fill_feedback(const BT::Blackboard & blackboard, Feedback & feedback)
{
  const auto goal = blackboard_value<geometry_msgs::msg::PoseStamped>(blackboard, "goal");
  if (!goal || !drone_->odometry()) {
    return;
  }
  const auto & odom = drone_->odometry().value();
  feedback.current_pose.header = odom.header;
  feedback.current_pose.pose = odom.pose.pose;
  const auto & p = odom.pose.pose.position;
  const auto & g = goal->pose.position;
  feedback.distance_remaining = static_cast<float>(std::hypot(g.x - p.x, g.y - p.y, g.z - p.z));
}

void
NavigationActionServer::fill_result(const BT::Blackboard &, Result & result)
{
  if (drone_->odometry()) {
    result.final_pose.header = drone_->odometry()->header;
    result.final_pose.pose = drone_->odometry()->pose.pose;
  }
}

// imaging

ImagingActionServer::ImagingActionServer(
  rclcpp_lifecycle::LifecycleNode & node, const std::string & action_name)
: BtActionServer(node, action_name)
{
  tree_ = tree_path(node.declare_parameter(action_name + ".tree", std::string()));
  output_dir_ = node.declare_parameter(action_name + ".output_dir", std::string("pilotaro_photos"));
}

std::string
ImagingActionServer::tree_for(const Goal & goal) const
{
  return (goal.camera.empty() || !drone_->has_camera(goal.camera)) ? "" : tree_;
}

void
ImagingActionServer::fill_blackboard(const Goal & goal, BT::Blackboard & blackboard)
{
  blackboard.set("camera", goal.camera);
  blackboard.set("label", goal.label.empty() ? std::string("picture") : goal.label);
  blackboard.set("output_dir", output_dir_);
}

void
ImagingActionServer::fill_result(const BT::Blackboard & blackboard, Result & result)
{
  result.image_path = blackboard_value<std::string>(blackboard, "image_path").value_or("");
  if (auto pose = blackboard_value<geometry_msgs::msg::PoseStamped>(blackboard, "pose")) {
    result.pose = *pose;
  }
  if (auto fix = blackboard_value<sensor_msgs::msg::NavSatFix>(blackboard, "fix")) {
    result.fix = *fix;
  }
}

}  // namespace pilotaro_easyfleet
