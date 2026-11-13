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

#ifndef PILOTARO_EASYFLEET__BTACTIONSERVER_HPP_
#define PILOTARO_EASYFLEET__BTACTIONSERVER_HPP_

#include <cctype>
#include <filesystem>
#include <memory>
#include <string>
#include <vector>

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "behaviortree_cpp/bt_factory.h"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"

#include "easyfleet_core/action_server_base.hpp"

#include "pilotaro_easyfleet/DroneLink.hpp"

namespace pilotaro_easyfleet
{

/**
 * @class BtActionServer
 * @brief EasyFleet action server that runs a BehaviorTree.CPP tree per goal.
 *
 * Same structure as the EasyNav navigation capability of easyfleet_example_deployments:
 * the BT nodes are plugins loaded by path (`bt_plugins` parameter) and get their
 * dependencies from the blackboard. Here the dependency is a DroneLink ("drone") on an
 * internal node in the robot namespace, spun from on_execute() by the same thread that
 * ticks the tree.
 *
 * Subclasses choose the tree for each goal and map goal, feedback and result to the
 * blackboard. ActionT::Result must have SUCCESS, ABORTED, CANCELED, error_code, error_msg.
 */
template<typename ActionT>
class BtActionServer : public easyfleet_core::ActionServerBase<ActionT>
{
public:
  using Base = easyfleet_core::ActionServerBase<ActionT>;
  using Goal = typename Base::Goal;
  using Feedback = typename Base::Feedback;
  using Result = typename Base::Result;
  using GoalHandleSharedPtr = typename Base::GoalHandleSharedPtr;

  /**
   * @brief Constructor
   * @param node lifecycle node of the capability
   * @param action_name name of the action (and of the capability)
   */
  BtActionServer(rclcpp_lifecycle::LifecycleNode & node, const std::string & action_name)
  : Base(node, action_name)
  {
    tick_rate_hz_ = node.declare_parameter(action_name + ".tick_rate_hz", 20.0);
    const auto bt_plugins = node.declare_parameter("bt_plugins", std::vector<std::string>());
    const auto cameras = node.declare_parameter("cameras", std::vector<std::string>());

    std::string internal_name = std::string(node.get_name()) + "_bt";
    for (auto & c : internal_name) {
      c = std::isalnum(static_cast<unsigned char>(c)) ? c : '_';
    }
    rclcpp::NodeOptions options;
    options.start_parameter_services(false);
    options.start_parameter_event_publisher(false);
    options.use_global_arguments(false);
    options.parameter_overrides({node.get_parameter("use_sim_time")});
    internal_node_ = std::make_shared<rclcpp::Node>(
      internal_name, node.get_namespace(), options);
    executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    executor_->add_node(internal_node_);
    drone_ = std::make_shared<DroneLink>(internal_node_, cameras);

    for (const auto & plugin : bt_plugins) {
      factory_.registerFromPlugin(plugin);
    }
  }

  ~BtActionServer() override
  {
    // on_execute() uses executor_ and drone_: stop it first
    this->stop();
  }

protected:
  /**
   * @brief Resolve a tree path from the parameters
   * @param path absolute, or relative to the share folder of pilotaro_easyfleet
   * @return absolute path, empty if path is empty
   */
  static std::string tree_path(const std::string & path)
  {
    if (path.empty() || std::filesystem::path(path).is_absolute()) {
      return path;
    }
    return (std::filesystem::path(ament_index_cpp::get_package_share_directory("pilotaro_easyfleet")) /
           path).string();
  }

  /**
   * @brief Tree to run for a goal
   * @return path of the BT XML, empty to reject the goal
   */
  virtual std::string tree_for(const Goal & goal) const = 0;

  /// Write the goal into the blackboard before the tree is built
  virtual void fill_blackboard(const Goal & goal, BT::Blackboard & blackboard)
  {
    (void)goal;
    (void)blackboard;
  }

  /// Fill the feedback after every tick
  virtual void fill_feedback(const BT::Blackboard & blackboard, Feedback & feedback)
  {
    (void)blackboard;
    (void)feedback;
  }

  /// Fill the result when the tree ends (on success and on failure)
  virtual void fill_result(const BT::Blackboard & blackboard, Result & result)
  {
    (void)blackboard;
    (void)result;
  }

  rclcpp_action::GoalResponse on_goal_received(
    const rclcpp_action::GoalUUID & uuid, std::shared_ptr<const Goal> goal) override
  {
    (void)uuid;
    return tree_for(*goal).empty() ?
           rclcpp_action::GoalResponse::REJECT : rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  void on_execute(const GoalHandleSharedPtr goal_handle) override
  {
    const auto goal = goal_handle->get_goal();
    auto blackboard = BT::Blackboard::create();
    blackboard->set("drone", drone_);
    fill_blackboard(*goal, *blackboard);

    // Bring the drone state up to date before the first tick
    executor_->spin_some();

    BT::Tree tree;
    try {
      tree = factory_.createTreeFromFile(tree_for(*goal), blackboard);
    } catch (const std::exception & e) {
      finish(goal_handle, Result::ABORTED, std::string("Cannot load the tree: ") + e.what());
      return;
    }

    auto feedback = std::make_shared<Feedback>();
    rclcpp::Rate rate(tick_rate_hz_);
    BT::NodeStatus status = BT::NodeStatus::RUNNING;
    while (status == BT::NodeStatus::RUNNING) {
      executor_->spin_some();
      if (goal_handle->is_canceling()) {
        tree.haltTree();
        finish(goal_handle, Result::CANCELED, "Canceled by the client", blackboard.get());
        return;
      }
      if (this->is_preempt_requested() || this->is_shutdown_requested()) {
        tree.haltTree();
        finish(goal_handle, Result::ABORTED, "Preempted or shutting down", blackboard.get());
        return;
      }

      status = tree.tickOnce();
      fill_feedback(*blackboard, *feedback);
      goal_handle->publish_feedback(feedback);
      rate.sleep();
    }

    if (status == BT::NodeStatus::SUCCESS) {
      finish(goal_handle, Result::SUCCESS, "", blackboard.get());
    } else {
      finish(goal_handle, Result::ABORTED, "The behavior tree failed", blackboard.get());
    }
  }

  DroneLink::SharedPtr drone_;       ///< Autopilot interface shared with the BT nodes

private:
  void finish(
    const GoalHandleSharedPtr & goal_handle, uint16_t code, const std::string & msg,
    const BT::Blackboard * blackboard = nullptr)
  {
    auto result = std::make_shared<Result>();
    if (blackboard) {
      fill_result(*blackboard, *result);
    }
    result->error_code = code;
    result->error_msg = msg;
    if (code == Result::SUCCESS) {
      goal_handle->succeed(result);
    } else if (code == Result::CANCELED) {
      goal_handle->canceled(result);
    } else {
      RCLCPP_WARN(this->logger(), "%s", msg.c_str());
      goal_handle->abort(result);
    }
  }

  double tick_rate_hz_;       ///< Tree tick rate [Hz]
  rclcpp::Node::SharedPtr internal_node_;       ///< Node of the DroneLink
  rclcpp::executors::SingleThreadedExecutor::SharedPtr executor_;       ///< Spun by on_execute()
  BT::BehaviorTreeFactory factory_;       ///< Factory with the bt_plugins
};

}  // namespace pilotaro_easyfleet

#endif  // PILOTARO_EASYFLEET__BTACTIONSERVER_HPP_
