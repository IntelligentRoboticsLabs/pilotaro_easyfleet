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

#ifndef PILOTARO_EASYFLEET__BT_NODES__MISSIONNODES_HPP_
#define PILOTARO_EASYFLEET__BT_NODES__MISSIONNODES_HPP_

#include <string>

#include "easyfleet_bt_nodes/call_capability.hpp"
#include "pilotaro_easyfleet_interfaces/action/flight.hpp"
#include "pilotaro_easyfleet_interfaces/action/imaging.hpp"

/**
 * Mission-level BT nodes that call the drone capabilities through EasyFleet, like
 * CallNavigation of easyfleet_bt_nodes (used as is for the "navigation" capability).
 */
namespace pilotaro_easyfleet
{

/**
 * @class CallFlight
 * @brief Calls /<robot>/flight with `command` (takeoff, land, loiter, arm, disarm).
 */
class CallFlight
  : public easyfleet_bt_nodes::CallCapability<pilotaro_easyfleet_interfaces::action::Flight>
{
public:
  CallFlight(const std::string & name, const BT::NodeConfig & config);
  static BT::PortsList providedPorts();

protected:
  bool make_goal(Goal & goal) override;
};

/**
 * @class CallImaging
 * @brief Calls /<robot>/imaging with `camera` and `label`, outputs `image_path`.
 */
class CallImaging
  : public easyfleet_bt_nodes::CallCapability<pilotaro_easyfleet_interfaces::action::Imaging>
{
public:
  CallImaging(const std::string & name, const BT::NodeConfig & config);
  static BT::PortsList providedPorts();

protected:
  bool make_goal(Goal & goal) override;
  BT::NodeStatus on_result(const GoalResult & result) override;
};

}  // namespace pilotaro_easyfleet

#endif  // PILOTARO_EASYFLEET__BT_NODES__MISSIONNODES_HPP_
