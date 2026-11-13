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

#ifndef PILOTARO_EASYFLEET__DRONECAPABILITIES_HPP_
#define PILOTARO_EASYFLEET__DRONECAPABILITIES_HPP_

#include <map>
#include <optional>
#include <string>

#include "geometry_msgs/msg/pose_stamped.hpp"

#include "easyfleet_core/capability.hpp"
#include "easyfleet_interfaces/action/navigation.hpp"
#include "pilotaro_easyfleet_interfaces/action/flight.hpp"
#include "pilotaro_easyfleet_interfaces/action/imaging.hpp"

#include "pilotaro_easyfleet/BtActionServer.hpp"

namespace pilotaro_easyfleet
{

/**
 * @class FlightActionServer
 * @brief "flight" capability: runs the tree configured for each command.
 *
 * Parameters: flight.commands (names) and flight.trees.<command> (BT XML path).
 */
class FlightActionServer : public BtActionServer<pilotaro_easyfleet_interfaces::action::Flight>
{
public:
  FlightActionServer(rclcpp_lifecycle::LifecycleNode & node, const std::string & action_name);

protected:
  std::string tree_for(const Goal & goal) const override;
  void fill_feedback(const BT::Blackboard & blackboard, Feedback & feedback) override;
  void fill_result(const BT::Blackboard & blackboard, Result & result) override;

private:
  std::map<std::string, std::string> trees_;       ///< command -> BT XML
};

/**
 * @class NavigationActionServer
 * @brief "navigation" capability (easyfleet_interfaces/Navigation) with 3D goals.
 *
 * The goal is the waypoint named by parameters_json {"goal_id": "<id>"} (what CallNavigation
 * sends) or, without it, target_pose. Unlike the EasyNav backend, z is honoured. The tree
 * gets "goal" (PoseStamped) and "cruise_altitude" (absolute z) on the blackboard.
 *
 * Parameters: navigation.tree, navigation.cruise_altitude, navigation.waypoint_ids,
 * navigation.waypoints.<id>.{frame_id, x, y, z, yaw}.
 */
class NavigationActionServer : public BtActionServer<easyfleet_interfaces::action::Navigation>
{
public:
  NavigationActionServer(rclcpp_lifecycle::LifecycleNode & node, const std::string & action_name);

protected:
  std::string tree_for(const Goal & goal) const override;
  void fill_blackboard(const Goal & goal, BT::Blackboard & blackboard) override;
  void fill_feedback(const BT::Blackboard & blackboard, Feedback & feedback) override;
  void fill_result(const BT::Blackboard & blackboard, Result & result) override;

private:
  std::optional<geometry_msgs::msg::PoseStamped> resolve(const Goal & goal) const;

  std::string tree_;       ///< BT XML
  double cruise_altitude_;       ///< Transit altitude, absolute z [m]
  std::map<std::string, geometry_msgs::msg::PoseStamped> waypoints_;       ///< Named goals
};

/**
 * @class ImagingActionServer
 * @brief "imaging" capability: takes a picture with one of the `cameras`.
 *
 * Parameters: imaging.tree, imaging.output_dir.
 */
class ImagingActionServer : public BtActionServer<pilotaro_easyfleet_interfaces::action::Imaging>
{
public:
  ImagingActionServer(rclcpp_lifecycle::LifecycleNode & node, const std::string & action_name);

protected:
  std::string tree_for(const Goal & goal) const override;
  void fill_blackboard(const Goal & goal, BT::Blackboard & blackboard) override;
  void fill_result(const BT::Blackboard & blackboard, Result & result) override;

private:
  std::string tree_;       ///< BT XML
  std::string output_dir_;       ///< Folder for the pictures
};

class FlightCapability : public easyfleet_core::Capability<FlightActionServer>
{
public:
  explicit FlightCapability(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : easyfleet_core::Capability<FlightActionServer>("flight", options) {}
};

class NavigationCapability : public easyfleet_core::Capability<NavigationActionServer>
{
public:
  explicit NavigationCapability(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : easyfleet_core::Capability<NavigationActionServer>("navigation", options) {}
};

class ImagingCapability : public easyfleet_core::Capability<ImagingActionServer>
{
public:
  explicit ImagingCapability(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : easyfleet_core::Capability<ImagingActionServer>("imaging", options) {}
};

}  // namespace pilotaro_easyfleet

#endif  // PILOTARO_EASYFLEET__DRONECAPABILITIES_HPP_
