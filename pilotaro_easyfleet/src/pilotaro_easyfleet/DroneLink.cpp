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

#include "pilotaro_easyfleet/DroneLink.hpp"

namespace pilotaro_easyfleet
{

DroneLink::DroneLink(rclcpp::Node::SharedPtr node, const std::vector<std::string> & cameras)
: node_(node)
{
  odometry_sub_ = node_->create_subscription<nav_msgs::msg::Odometry>(
    "odometry", rclcpp::SensorDataQoS().keep_last(1),
    [this](nav_msgs::msg::Odometry::ConstSharedPtr msg) {odometry_ = *msg;});
  mode_sub_ = node_->create_subscription<std_msgs::msg::String>(
    "mode", rclcpp::QoS(1).transient_local().reliable(),
    [this](std_msgs::msg::String::ConstSharedPtr msg) {mode_ = msg->data;});
  fix_sub_ = node_->create_subscription<sensor_msgs::msg::NavSatFix>(
    "navsat", rclcpp::SensorDataQoS().keep_last(1),
    [this](sensor_msgs::msg::NavSatFix::ConstSharedPtr msg) {fix_ = *msg;});

  for (const auto & camera : cameras) {
    images_[camera] = nullptr;
    image_subs_.push_back(
      node_->create_subscription<sensor_msgs::msg::Image>(
        camera + "/image", rclcpp::SensorDataQoS().keep_last(1),
        [this, camera](sensor_msgs::msg::Image::ConstSharedPtr msg) {images_[camera] = msg;}));
  }

  setpoint_pub_ = node_->create_publisher<geometry_msgs::msg::PoseStamped>("offboard/pose", 10);

  for (const auto & service : {"arming", "takeoff", "landing", "loiter", "offboard"}) {
    triggers_[service] = node_->create_client<Trigger>(service);
  }
}

sensor_msgs::msg::Image::ConstSharedPtr
DroneLink::image(const std::string & camera) const
{
  const auto it = images_.find(camera);
  return it == images_.end() ? nullptr : it->second;
}

void
DroneLink::publish_setpoint(geometry_msgs::msg::PoseStamped pose)
{
  pose.header.stamp = now();
  setpoint_pub_->publish(pose);
}

rclcpp::Client<DroneLink::Trigger>::SharedPtr
DroneLink::trigger(const std::string & service) const
{
  const auto it = triggers_.find(service);
  return it == triggers_.end() ? nullptr : it->second;
}

}  // namespace pilotaro_easyfleet
