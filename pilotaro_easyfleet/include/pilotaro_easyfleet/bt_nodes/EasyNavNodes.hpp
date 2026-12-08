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

#ifndef PILOTARO_EASYFLEET__BT_NODES__EASYNAVNODES_HPP_
#define PILOTARO_EASYFLEET__BT_NODES__EASYNAVNODES_HPP_

#include <optional>
#include <string>

#include "behaviortree_cpp/action_node.h"
#include "easynav_system/GoalManagerClient.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"

#include "pilotaro_easyfleet/DroneLink.hpp"

/**
 * BT.CPP nodes that fly the pilotaro drone with EasyNav (option B of the navigation). Like the
 * drone nodes, they read the DroneLink from the blackboard entry "drone" and never spin.
 */
namespace pilotaro_easyfleet
{

/**
 * @class EasyNavTransit
 * @brief Flies to the xy of `goal` at a fixed `altitude`, planned and controlled by EasyNav.
 *
 * The goal goes to EasyNav (running in the robot namespace) through a GoalManagerClient,
 * in the frame `frame_id`, the map frame of EasyNav. While EasyNav navigates, its cmd_vel
 * (body frame unicycle: linear.x, angular.z) is turned into offboard/twist for pilotaro (world
 * frame velocity and yaw rate), with a vertical velocity that holds `altitude`. It calls the
 * offboard service if the drone is not in OFFBOARD yet. SUCCESS when EasyNav finishes the goal.
 */
class EasyNavTransit : public BT::StatefulActionNode
{
public:
  EasyNavTransit(const std::string & name, const BT::NodeConfig & config);
  static BT::PortsList providedPorts();
  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override;

private:
  /// Publish the velocity setpoint of the last cmd_vel (zero if it is too old)
  void publish_twist();

  DroneLink::SharedPtr drone_;
  easynav::GoalManagerClient::SharedPtr gm_client_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr twist_pub_;

  geometry_msgs::msg::Twist cmd_vel_;       ///< Last command of EasyNav
  rclcpp::Time cmd_vel_stamp_;       ///< When it arrived
  geometry_msgs::msg::PoseStamped target_;       ///< Goal sent to EasyNav
  double altitude_ {0.0};       ///< z held during the transit
  bool goal_sent_ {false};
  rclcpp::Time start_;
  std::optional<rclcpp::Client<DroneLink::Trigger>::SharedFuture> offboard_future_;
};

}  // namespace pilotaro_easyfleet

#endif  // PILOTARO_EASYFLEET__BT_NODES__EASYNAVNODES_HPP_
