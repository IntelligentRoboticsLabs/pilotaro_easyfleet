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

// Hosts the EasyFleet capabilities of one pilotaro drone (same structure as robot_node of
// easyfleet_fake_alone_deployment). Run it in the robot namespace: the namespace is the
// robot id for EasyFleet and the capabilities talk to the autopilot with relative names.

#include <filesystem>
#include <memory>
#include <string>
#include <vector>

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"

#include "easyfleet_core/spin_utils.hpp"

#include "pilotaro_easyfleet/DroneCapabilities.hpp"

namespace
{

using LifecycleNodePtr = std::shared_ptr<rclcpp_lifecycle::LifecycleNode>;

LifecycleNodePtr make_capability(const std::string & name, const std::string & description)
{
  rclcpp::NodeOptions options;
  options.parameter_overrides({rclcpp::Parameter("capabilities_file", description)});

  if (name == "flight") {
    return std::make_shared<pilotaro_easyfleet::FlightCapability>(options);
  }
  if (name == "navigation") {
    return std::make_shared<pilotaro_easyfleet::NavigationCapability>(options);
  }
  if (name == "imaging") {
    return std::make_shared<pilotaro_easyfleet::ImagingCapability>(options);
  }
  return nullptr;
}

bool reaches(const LifecycleNodePtr & node, uint8_t state)
{
  return node->get_current_state().id() == state;
}

}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);

  auto config_node = std::make_shared<rclcpp::Node>("robot_config");
  const auto names = config_node->declare_parameter("capabilities", std::vector<std::string>());
  const auto config_subdir = config_node->declare_parameter("config_subdir", std::string());
  const std::filesystem::path config_dir =
    std::filesystem::path(ament_index_cpp::get_package_share_directory("pilotaro_easyfleet")) /
    "config" / config_subdir;

  std::vector<LifecycleNodePtr> nodes;
  for (const auto & name : names) {
    auto node = make_capability(name, (config_dir / (name + ".json")).string());
    if (!node) {
      RCLCPP_FATAL(config_node->get_logger(), "Unknown capability '%s'", name.c_str());
      rclcpp::shutdown();
      return 1;
    }
    nodes.push_back(node);
  }
  if (nodes.empty()) {
    RCLCPP_FATAL(config_node->get_logger(), "No 'capabilities' configured");
    rclcpp::shutdown();
    return 1;
  }

  for (const auto & node : nodes) {
    node->configure();
    node->activate();
    if (!reaches(node, lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE)) {
      RCLCPP_FATAL(node->get_logger(), "Failed to activate");
      rclcpp::shutdown();
      return 1;
    }
  }

  rclcpp::executors::SingleThreadedExecutor executor;
  for (const auto & node : nodes) {
    executor.add_node(node->get_node_base_interface());
  }
  easyfleet_core::spin_until_shutdown(executor);
  for (const auto & node : nodes) {
    executor.remove_node(node->get_node_base_interface());
  }

  for (const auto & node : nodes) {
    if (reaches(node, lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE)) {
      node->deactivate();
    }
    if (reaches(node, lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE)) {
      node->cleanup();
    }
    node->shutdown();
  }

  rclcpp::shutdown();
  return 0;
}
