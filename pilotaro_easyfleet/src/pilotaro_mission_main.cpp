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

// Runs a mission behavior tree whose leaves call EasyFleet capabilities (CallFlight,
// CallNavigation, CallImaging...). EasyFleet does not ship a tree runner, so this is it.
// Parameters: mission_tree (BT XML), bt_plugins (BT.CPP plugin libraries), robot (written
// to the blackboard entry "robot"), tick_rate_hz.

#include <chrono>
#include <string>
#include <vector>

#include "behaviortree_cpp/bt_factory.h"
#include "behaviortree_cpp/loggers/bt_cout_logger.h"
#include "rclcpp/rclcpp.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("pilotaro_mission");

  const auto mission_tree = node->declare_parameter("mission_tree", std::string());
  const auto bt_plugins = node->declare_parameter("bt_plugins", std::vector<std::string>());
  const auto robot = node->declare_parameter("robot", std::string("x500"));
  const auto tick_rate_hz = node->declare_parameter("tick_rate_hz", 10.0);

  BT::BehaviorTreeFactory factory;
  for (const auto & plugin : bt_plugins) {
    factory.registerFromPlugin(plugin);
  }

  auto blackboard = BT::Blackboard::create();
  blackboard->set("robot", robot);

  BT::Tree tree;
  try {
    tree = factory.createTreeFromFile(mission_tree, blackboard);
  } catch (const std::exception & e) {
    RCLCPP_FATAL(node->get_logger(), "Cannot load %s: %s", mission_tree.c_str(), e.what());
    rclcpp::shutdown();
    return 1;
  }
  BT::StdCoutLogger logger(tree);

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);

  RCLCPP_INFO(node->get_logger(), "Running %s for robot '%s'", mission_tree.c_str(), robot.c_str());
  rclcpp::Rate rate(tick_rate_hz);
  BT::NodeStatus status = BT::NodeStatus::RUNNING;
  while (rclcpp::ok() && status == BT::NodeStatus::RUNNING) {
    executor.spin_some();
    status = tree.tickOnce();
    rate.sleep();
  }
  if (!rclcpp::ok()) {
    tree.haltTree();
  }

  RCLCPP_INFO(node->get_logger(), "Mission finished: %s", BT::toStr(status).c_str());
  rclcpp::shutdown();
  return status == BT::NodeStatus::SUCCESS ? 0 : 1;
}
