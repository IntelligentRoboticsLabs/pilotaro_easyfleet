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

#ifndef PILOTARO_EASYFLEET__BT_NODES__DRONENODES_HPP_
#define PILOTARO_EASYFLEET__BT_NODES__DRONENODES_HPP_

#include <optional>
#include <string>

#include "behaviortree_cpp/action_node.h"
#include "behaviortree_cpp/condition_node.h"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "sensor_msgs/msg/nav_sat_fix.hpp"

#include "pilotaro_easyfleet/DroneLink.hpp"

/**
 * BT.CPP nodes with the primitives of the pilotaro drone. They read the DroneLink from the
 * blackboard entry "drone" and never spin: the capability that ticks the tree does.
 */
namespace pilotaro_easyfleet
{

/**
 * @class TriggerNode
 * @brief Calls one Trigger service of the autopilot and returns its success.
 *
 * Registered as Arm, Disarm, Takeoff, Land, Loiter and Offboard. Arm and Disarm return
 * SUCCESS without calling when the drone is already in that state, since the autopilot
 * "arming" service toggles.
 */
class TriggerNode : public BT::StatefulActionNode
{
public:
  TriggerNode(
    const std::string & name, const BT::NodeConfig & config, std::string service,
    std::string skip_condition = "");

  static BT::PortsList providedPorts();

  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override;

private:
  DroneLink::SharedPtr drone_;
  std::string service_;       ///< Autopilot service to call
  std::string skip_condition_;       ///< "armed", "disarmed" or "" (never skip)
  rclcpp::Client<DroneLink::Trigger>::SharedFuture future_;
  bool sent_{false};
  rclcpp::Time start_;
};

/**
 * @class IsMode
 * @brief SUCCESS if the autopilot mode is one of `mode` ("LOITER|OFFBOARD").
 */
class IsMode : public BT::ConditionNode
{
public:
  IsMode(const std::string & name, const BT::NodeConfig & config);
  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;

private:
  DroneLink::SharedPtr drone_;
};

/**
 * @class WaitForMode
 * @brief RUNNING until the autopilot mode is one of `mode`, FAILURE after `timeout`.
 */
class WaitForMode : public BT::StatefulActionNode
{
public:
  WaitForMode(const std::string & name, const BT::NodeConfig & config);
  static BT::PortsList providedPorts();
  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override {}

private:
  DroneLink::SharedPtr drone_;
  rclcpp::Time start_;
};

/**
 * @class FlyTo
 * @brief Streams a position setpoint until the drone holds it.
 *
 * The target is `goal`, with its xy replaced by the current position if `use_goal_xy` is
 * false (latched on start) and its z replaced by `altitude` if given. With
 * `engage_offboard`, it calls the offboard service once the setpoint is streaming. When it
 * stops streaming the autopilot falls back to LOITER by itself.
 */
class FlyTo : public BT::StatefulActionNode
{
public:
  FlyTo(const std::string & name, const BT::NodeConfig & config);
  static BT::PortsList providedPorts();
  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override {}

private:
  DroneLink::SharedPtr drone_;
  geometry_msgs::msg::PoseStamped target_;
  rclcpp::Time start_;
  std::optional<rclcpp::Client<DroneLink::Trigger>::SharedFuture> offboard_future_;
};

/**
 * @class TakePicture
 * @brief Saves the first image of `camera` newer than the start of the node as PNG.
 */
class TakePicture : public BT::StatefulActionNode
{
public:
  TakePicture(const std::string & name, const BT::NodeConfig & config);
  static BT::PortsList providedPorts();
  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override {}

private:
  DroneLink::SharedPtr drone_;
  rclcpp::Time start_;
};

}  // namespace pilotaro_easyfleet

#endif  // PILOTARO_EASYFLEET__BT_NODES__DRONENODES_HPP_
