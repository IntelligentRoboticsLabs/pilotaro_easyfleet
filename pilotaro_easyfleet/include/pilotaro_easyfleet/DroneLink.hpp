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

#ifndef PILOTARO_EASYFLEET__DRONELINK_HPP_
#define PILOTARO_EASYFLEET__DRONELINK_HPP_

#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "std_msgs/msg/string.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/nav_sat_fix.hpp"

namespace pilotaro_easyfleet
{

/**
 * @class DroneLink
 * @brief ROS interface of pilotaro shared by every BT node of a capability.
 *
 * It lives on the capability's internal node, which is in the robot namespace, so all the
 * names are relative: odometry, mode, navsat, offboard/pose, <camera>/image and the Trigger
 * services arming, takeoff, landing, loiter and offboard.
 *
 * Not thread safe: the capability spins the node and ticks the tree from the same thread.
 */
class DroneLink
{
public:
  using SharedPtr = std::shared_ptr<DroneLink>;
  using Trigger = std_srvs::srv::Trigger;

  /**
   * @brief Constructor
   * @param node node in the robot namespace
   * @param cameras names of the cameras whose images are kept
   */
  DroneLink(rclcpp::Node::SharedPtr node, const std::vector<std::string> & cameras);

  rclcpp::Node::SharedPtr node() const {return node_;}
  rclcpp::Time now() const {return node_->now();}

  /// Last odometry (world frame), if any
  const std::optional<nav_msgs::msg::Odometry> & odometry() const {return odometry_;}
  /// Last autopilot mode ("" until received)
  const std::string & mode() const {return mode_;}
  /// Last GPS fix, if any
  const std::optional<sensor_msgs::msg::NavSatFix> & fix() const {return fix_;}
  /// Last image of a camera, nullptr if none or unknown camera
  sensor_msgs::msg::Image::ConstSharedPtr image(const std::string & camera) const;
  /// Whether the camera is one of the subscribed ones
  bool has_camera(const std::string & camera) const {return images_.count(camera) > 0;}

  /**
   * @brief Publish a position setpoint on offboard/pose
   * @param pose setpoint in the odometry frame
   */
  void publish_setpoint(geometry_msgs::msg::PoseStamped pose);

  /**
   * @brief Trigger client of the autopilot
   * @param service arming, takeoff, landing, loiter or offboard
   * @return client, nullptr if the service is unknown
   */
  rclcpp::Client<Trigger>::SharedPtr trigger(const std::string & service) const;

private:
  rclcpp::Node::SharedPtr node_;       ///< Node in the robot namespace
  std::optional<nav_msgs::msg::Odometry> odometry_;       ///< Last odometry
  std::optional<sensor_msgs::msg::NavSatFix> fix_;       ///< Last GPS fix
  std::string mode_;       ///< Last autopilot mode
  std::map<std::string, sensor_msgs::msg::Image::ConstSharedPtr> images_;  ///< Per camera

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odometry_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr mode_sub_;
  rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr fix_sub_;
  std::vector<rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr> image_subs_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr setpoint_pub_;
  std::map<std::string, rclcpp::Client<Trigger>::SharedPtr> triggers_;
};

}  // namespace pilotaro_easyfleet

#endif  // PILOTARO_EASYFLEET__DRONELINK_HPP_
