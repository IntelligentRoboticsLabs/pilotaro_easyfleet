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

#include "pilotaro_easyfleet/bt_nodes/DroneNodes.hpp"

#include <chrono>
#include <cmath>
#include <filesystem>
#include <limits>
#include <memory>
#include <sstream>
#include <string>
#include <utility>

#include "behaviortree_cpp/bt_factory.h"
#include "cv_bridge/cv_bridge.hpp"
#include "opencv2/imgcodecs.hpp"

namespace pilotaro_easyfleet
{

namespace
{

DroneLink::SharedPtr get_drone(const BT::NodeConfig & config, const std::string & name)
{
  DroneLink::SharedPtr drone;
  if (!config.blackboard->get("drone", drone) || !drone) {
    throw BT::RuntimeError(name + ": missing 'drone' entry on the blackboard");
  }
  return drone;
}

bool mode_matches(const std::string & mode, const std::string & modes)
{
  std::stringstream stream(modes);
  std::string item;
  while (std::getline(stream, item, '|')) {
    if (item == mode) {
      return true;
    }
  }
  return false;
}

double elapsed(const DroneLink & drone, const rclcpp::Time & start)
{
  return (drone.now() - start).seconds();
}

}  // namespace

// TriggerNode

TriggerNode::TriggerNode(
  const std::string & name, const BT::NodeConfig & config, std::string service,
  std::string skip_condition)
: BT::StatefulActionNode(name, config),
  drone_(get_drone(config, name)),
  service_(std::move(service)),
  skip_condition_(std::move(skip_condition))
{
}

BT::PortsList
TriggerNode::providedPorts()
{
  return {BT::InputPort<double>("timeout", 5.0, "seconds to wait for the service")};
}

BT::NodeStatus
TriggerNode::onStart()
{
  const bool disarmed = drone_->mode() == "DISARMED";
  if ((skip_condition_ == "armed" && !drone_->mode().empty() && !disarmed) ||
    (skip_condition_ == "disarmed" && disarmed))
  {
    return BT::NodeStatus::SUCCESS;
  }
  sent_ = false;
  start_ = drone_->now();
  return onRunning();
}

BT::NodeStatus
TriggerNode::onRunning()
{
  const auto client = drone_->trigger(service_);
  if (!sent_) {
    if (client->service_is_ready()) {
      future_ = client->async_send_request(
        std::make_shared<DroneLink::Trigger::Request>()).future.share();
      sent_ = true;
    } else if (elapsed(*drone_, start_) > getInput<double>("timeout").value_or(5.0)) {
      RCLCPP_ERROR(drone_->node()->get_logger(), "Service %s not available", service_.c_str());
      return BT::NodeStatus::FAILURE;
    }
    return BT::NodeStatus::RUNNING;
  }
  if (future_.wait_for(std::chrono::seconds(0)) != std::future_status::ready) {
    return BT::NodeStatus::RUNNING;
  }
  const auto response = future_.get();
  if (!response->success) {
    RCLCPP_WARN(
      drone_->node()->get_logger(), "%s: %s", service_.c_str(), response->message.c_str());
    return BT::NodeStatus::FAILURE;
  }
  return BT::NodeStatus::SUCCESS;
}

void
TriggerNode::onHalted()
{
  sent_ = false;
}

// IsMode

IsMode::IsMode(const std::string & name, const BT::NodeConfig & config)
: BT::ConditionNode(name, config), drone_(get_drone(config, name))
{
}

BT::PortsList
IsMode::providedPorts()
{
  return {BT::InputPort<std::string>("mode", "modes separated by '|'")};
}

BT::NodeStatus
IsMode::tick()
{
  return mode_matches(drone_->mode(), getInput<std::string>("mode").value_or("")) ?
         BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
}

// WaitForMode

WaitForMode::WaitForMode(const std::string & name, const BT::NodeConfig & config)
: BT::StatefulActionNode(name, config), drone_(get_drone(config, name))
{
}

BT::PortsList
WaitForMode::providedPorts()
{
  return {
    BT::InputPort<std::string>("mode", "modes separated by '|'"),
    BT::InputPort<double>("timeout", 60.0, "seconds"),
  };
}

BT::NodeStatus
WaitForMode::onStart()
{
  start_ = drone_->now();
  return onRunning();
}

BT::NodeStatus
WaitForMode::onRunning()
{
  if (mode_matches(drone_->mode(), getInput<std::string>("mode").value_or(""))) {
    return BT::NodeStatus::SUCCESS;
  }
  if (elapsed(*drone_, start_) > getInput<double>("timeout").value_or(60.0)) {
    RCLCPP_WARN(
      drone_->node()->get_logger(), "WaitForMode: still %s after the timeout",
      drone_->mode().c_str());
    return BT::NodeStatus::FAILURE;
  }
  return BT::NodeStatus::RUNNING;
}

// FlyTo

FlyTo::FlyTo(const std::string & name, const BT::NodeConfig & config)
: BT::StatefulActionNode(name, config), drone_(get_drone(config, name))
{
}

BT::PortsList
FlyTo::providedPorts()
{
  return {
    BT::InputPort<geometry_msgs::msg::PoseStamped>("goal", "target pose (odometry frame)"),
    BT::InputPort<bool>("use_goal_xy", true, "false: keep the current xy"),
    BT::InputPort<double>(
      "altitude", std::numeric_limits<double>::quiet_NaN(), "z to use instead of the goal's"),
    BT::InputPort<double>("tolerance", 0.3, "position tolerance [m]"),
    BT::InputPort<double>("max_speed", 0.2, "speed below which the goal is held [m/s]"),
    BT::InputPort<double>("timeout", 300.0, "seconds"),
    BT::InputPort<bool>("engage_offboard", true, "call the offboard service if needed"),
    BT::OutputPort<double>("distance", "distance to the target [m]"),
  };
}

BT::NodeStatus
FlyTo::onStart()
{
  const auto goal = getInput<geometry_msgs::msg::PoseStamped>("goal");
  if (!goal || !drone_->odometry()) {
    RCLCPP_ERROR(drone_->node()->get_logger(), "FlyTo: no goal or no odometry");
    return BT::NodeStatus::FAILURE;
  }
  target_ = goal.value();
  if (!getInput<bool>("use_goal_xy").value_or(true)) {
    target_.pose.position.x = drone_->odometry()->pose.pose.position.x;
    target_.pose.position.y = drone_->odometry()->pose.pose.position.y;
  }
  const double altitude = getInput<double>("altitude").value_or(std::nan(""));
  if (std::isfinite(altitude)) {
    target_.pose.position.z = altitude;
  }
  start_ = drone_->now();
  offboard_future_.reset();
  drone_->publish_setpoint(target_);
  return BT::NodeStatus::RUNNING;
}

BT::NodeStatus
FlyTo::onRunning()
{
  drone_->publish_setpoint(target_);

  if (getInput<bool>("engage_offboard").value_or(true) && drone_->mode() != "OFFBOARD") {
    // The autopilot only accepts offboard once it has received a setpoint
    const auto client = drone_->trigger("offboard");
    if (!offboard_future_ && elapsed(*drone_, start_) > 0.3 && client->service_is_ready()) {
      offboard_future_ = client->async_send_request(
        std::make_shared<DroneLink::Trigger::Request>()).future.share();
    }
    const bool answered = offboard_future_ &&
      offboard_future_->wait_for(std::chrono::seconds(0)) == std::future_status::ready;
    if (answered && !offboard_future_->get()->success) {
      RCLCPP_ERROR(
        drone_->node()->get_logger(), "FlyTo: %s", offboard_future_->get()->message.c_str());
      return BT::NodeStatus::FAILURE;
    }
  }

  const auto & odom = drone_->odometry().value();
  const auto & p = odom.pose.pose.position;
  const auto & t = target_.pose.position;
  const auto & v = odom.twist.twist.linear;
  const double distance = std::hypot(t.x - p.x, t.y - p.y, t.z - p.z);
  setOutput("distance", distance);

  if (distance < getInput<double>("tolerance").value_or(0.3) &&
    std::hypot(v.x, v.y, v.z) < getInput<double>("max_speed").value_or(0.2) &&
    drone_->mode() == "OFFBOARD")
  {
    return BT::NodeStatus::SUCCESS;
  }
  if (elapsed(*drone_, start_) > getInput<double>("timeout").value_or(300.0)) {
    RCLCPP_WARN(drone_->node()->get_logger(), "FlyTo: timeout, %.2f m left", distance);
    return BT::NodeStatus::FAILURE;
  }
  return BT::NodeStatus::RUNNING;
}

// TakePicture

TakePicture::TakePicture(const std::string & name, const BT::NodeConfig & config)
: BT::StatefulActionNode(name, config), drone_(get_drone(config, name))
{
}

BT::PortsList
TakePicture::providedPorts()
{
  return {
    BT::InputPort<std::string>("camera", "camera name, topic <camera>/image"),
    BT::InputPort<std::string>("label", "picture", "used in the file name"),
    BT::InputPort<std::string>("output_dir", "folder for the pictures"),
    BT::InputPort<double>("timeout", 10.0, "seconds to wait for a new image"),
    BT::OutputPort<std::string>("image_path", "path of the saved picture"),
    BT::OutputPort<geometry_msgs::msg::PoseStamped>("pose", "drone pose at the picture"),
    BT::OutputPort<sensor_msgs::msg::NavSatFix>("fix", "GPS fix at the picture"),
  };
}

BT::NodeStatus
TakePicture::onStart()
{
  start_ = drone_->now();
  return BT::NodeStatus::RUNNING;
}

BT::NodeStatus
TakePicture::onRunning()
{
  const auto camera = getInput<std::string>("camera").value_or("");
  const auto image = drone_->image(camera);
  if (!image || rclcpp::Time(image->header.stamp, start_.get_clock_type()) < start_) {
    if (elapsed(*drone_, start_) > getInput<double>("timeout").value_or(10.0)) {
      RCLCPP_ERROR(drone_->node()->get_logger(), "TakePicture: no image from %s", camera.c_str());
      return BT::NodeStatus::FAILURE;
    }
    return BT::NodeStatus::RUNNING;
  }

  const std::filesystem::path dir = getInput<std::string>("output_dir").value_or(".");
  std::filesystem::create_directories(dir);
  const auto path = dir / (getInput<std::string>("label").value_or("picture") + "_" + camera +
    "_" + std::to_string(image->header.stamp.sec) + ".png");

  try {
    const auto cv_image = cv_bridge::toCvShare(image, "bgr8");
    if (!cv::imwrite(path.string(), cv_image->image)) {
      RCLCPP_ERROR(drone_->node()->get_logger(), "TakePicture: cannot write %s", path.c_str());
      return BT::NodeStatus::FAILURE;
    }
  } catch (const cv_bridge::Exception & e) {
    RCLCPP_ERROR(drone_->node()->get_logger(), "TakePicture: %s", e.what());
    return BT::NodeStatus::FAILURE;
  }

  setOutput("image_path", path.string());
  if (drone_->odometry()) {
    geometry_msgs::msg::PoseStamped pose;
    pose.header = drone_->odometry()->header;
    pose.pose = drone_->odometry()->pose.pose;
    setOutput("pose", pose);
  }
  if (drone_->fix()) {
    setOutput("fix", drone_->fix().value());
  }
  return BT::NodeStatus::SUCCESS;
}

}  // namespace pilotaro_easyfleet

BT_REGISTER_NODES(factory)
{
  using pilotaro_easyfleet::TriggerNode;
  const auto trigger = [&factory](const std::string & id, const std::string & service,
    const std::string & skip) {
      BT::NodeBuilder builder = [service, skip](const std::string & name,
        const BT::NodeConfig & config) {
          return std::make_unique<TriggerNode>(name, config, service, skip);
        };
      factory.registerBuilder(
        BT::CreateManifest<TriggerNode>(id, TriggerNode::providedPorts()), builder);
    };
  trigger("Arm", "arming", "armed");
  trigger("Disarm", "arming", "disarmed");
  trigger("Takeoff", "takeoff", "");
  trigger("Land", "landing", "");
  trigger("Loiter", "loiter", "");
  trigger("Offboard", "offboard", "");

  factory.registerNodeType<pilotaro_easyfleet::IsMode>("IsMode");
  factory.registerNodeType<pilotaro_easyfleet::WaitForMode>("WaitForMode");
  factory.registerNodeType<pilotaro_easyfleet::FlyTo>("FlyTo");
  factory.registerNodeType<pilotaro_easyfleet::TakePicture>("TakePicture");
}
