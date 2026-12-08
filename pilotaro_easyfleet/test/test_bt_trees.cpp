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

#include <gtest/gtest.h>

#include <memory>
#include <string>

#include "pilotaro_easyfleet/PackageShare.hpp"
#include "behaviortree_cpp/bt_factory.h"
#include "rclcpp/rclcpp.hpp"

#include "pilotaro_easyfleet/DroneLink.hpp"

// Every tree of the package must build with the plugins that run it

class TreesTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  void SetUp() override
  {
    node_ = std::make_shared<rclcpp::Node>("test_trees", "x500");
    blackboard_ = BT::Blackboard::create();
    blackboard_->set(
      "drone", std::make_shared<pilotaro_easyfleet::DroneLink>(
        node_, std::vector<std::string>{"camera_down"}));
  }

  void expect_builds(BT::BehaviorTreeFactory & factory, const std::string & tree)
  {
    EXPECT_NO_THROW(
      [[maybe_unused]] auto built =
      factory.createTreeFromFile(std::string(TREES_DIR) + "/" + tree, blackboard_)) << tree;
  }

  rclcpp::Node::SharedPtr node_;
  BT::Blackboard::Ptr blackboard_;
};

TEST_F(TreesTest, CapabilityTreesBuild)
{
  BT::BehaviorTreeFactory factory;
  factory.registerFromPlugin(DRONE_BT_NODES);
  for (const auto & tree : {"flight_takeoff.xml", "flight_land.xml", "flight_loiter.xml",
      "flight_arm.xml", "flight_disarm.xml", "navigate.xml", "take_picture.xml"})
  {
    expect_builds(factory, tree);
  }
}

TEST_F(TreesTest, EasyNavTreeBuilds)
{
  BT::BehaviorTreeFactory factory;
  factory.registerFromPlugin(DRONE_BT_NODES);
  factory.registerFromPlugin(EASYNAV_BT_NODES);
  expect_builds(factory, "navigate_easynav.xml");
}

TEST_F(TreesTest, MissionTreeBuilds)
{
  BT::BehaviorTreeFactory factory;
  factory.registerFromPlugin(MISSION_BT_NODES);
  factory.registerFromPlugin(
    (pilotaro_easyfleet::get_package_prefix_path("easyfleet_bt_nodes") /
    "lib" / "libeasyfleet_capability_bt_nodes.so").string());
  expect_builds(factory, "disaster_photo_mission.xml");
  expect_builds(factory, "disaster_photo_mission_easynav.xml");
}

TEST_F(TreesTest, IsModeFailsWithoutAutopilot)
{
  BT::BehaviorTreeFactory factory;
  factory.registerFromPlugin(DRONE_BT_NODES);
  auto tree = factory.createTreeFromText(
    R"(<root BTCPP_format="4"><BehaviorTree ID="T"><IsMode mode="LOITER"/></BehaviorTree></root>)",
    blackboard_);
  EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::FAILURE);
}
