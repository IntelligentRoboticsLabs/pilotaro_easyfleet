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

#include "pilotaro_easyfleet/bt_nodes/MissionNodes.hpp"

#include <string>

#include "behaviortree_cpp/bt_factory.h"

namespace pilotaro_easyfleet
{

CallFlight::CallFlight(const std::string & name, const BT::NodeConfig & config)
: CallCapability(name, config, "flight")
{
}

BT::PortsList
CallFlight::providedPorts()
{
  auto ports = base_ports();
  ports.insert(BT::InputPort<std::string>("command", "takeoff, land, loiter, arm or disarm"));
  return ports;
}

bool
CallFlight::make_goal(Goal & goal)
{
  const auto command = getInput<std::string>("command");
  if (!command || command.value().empty()) {
    error("needs the 'command' input port");
    return false;
  }
  goal.command = command.value();
  return true;
}

CallImaging::CallImaging(const std::string & name, const BT::NodeConfig & config)
: CallCapability(name, config, "imaging")
{
}

BT::PortsList
CallImaging::providedPorts()
{
  auto ports = base_ports();
  ports.insert(BT::InputPort<std::string>("camera", "camera name, e.g. camera_down"));
  ports.insert(BT::InputPort<std::string>("label", "", "used in the file name"));
  ports.insert(BT::OutputPort<std::string>("image_path", "path of the saved picture"));
  return ports;
}

bool
CallImaging::make_goal(Goal & goal)
{
  const auto camera = getInput<std::string>("camera");
  if (!camera || camera.value().empty()) {
    error("needs the 'camera' input port");
    return false;
  }
  goal.camera = camera.value();
  goal.label = getInput<std::string>("label").value_or("");
  return true;
}

BT::NodeStatus
CallImaging::on_result(const GoalResult & result)
{
  if (result.result) {
    setOutput("image_path", result.result->image_path);
  }
  return CallCapability::on_result(result);
}

}  // namespace pilotaro_easyfleet

BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<pilotaro_easyfleet::CallFlight>("CallFlight");
  factory.registerNodeType<pilotaro_easyfleet::CallImaging>("CallImaging");
}
