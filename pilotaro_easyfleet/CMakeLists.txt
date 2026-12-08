# Copyright 2026 Juan S. Cely G.
# Copyright 2026 Intelligent Robotics Lab, Universidad Rey Juan Carlos
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     https://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

cmake_minimum_required(VERSION 3.20)
project(pilotaro_easyfleet)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(behaviortree_cpp REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgcodecs)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(easyfleet_core REQUIRED)
find_package(easyfleet_interfaces REQUIRED)
find_package(easyfleet_bt_nodes REQUIRED)
find_package(pilotaro_easyfleet_interfaces REQUIRED)
find_package(easynav_system REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)

# Autopilot interface shared by the capabilities and the drone BT nodes
add_library(${PROJECT_NAME} SHARED
  src/${PROJECT_NAME}/DroneLink.cpp
  src/${PROJECT_NAME}/DroneCapabilities.cpp
)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)
target_link_libraries(${PROJECT_NAME} PUBLIC
  ament_index_cpp::ament_index_cpp
  rclcpp::rclcpp
  rclcpp_action::rclcpp_action
  rclcpp_lifecycle::rclcpp_lifecycle
  behaviortree_cpp::behaviortree_cpp
  easyfleet_core::easyfleet_core
  ${easyfleet_interfaces_TARGETS}
  ${pilotaro_easyfleet_interfaces_TARGETS}
  ${std_msgs_TARGETS}
  ${std_srvs_TARGETS}
  ${nav_msgs_TARGETS}
  ${geometry_msgs_TARGETS}
  ${sensor_msgs_TARGETS}
  PRIVATE
  nlohmann_json::nlohmann_json
)

# BT.CPP plugin with the drone primitives, loaded by the capabilities (bt_plugins)
add_library(pilotaro_drone_bt_nodes SHARED
  src/${PROJECT_NAME}/bt_nodes/DroneNodes.cpp
)
target_link_libraries(pilotaro_drone_bt_nodes PUBLIC
  ${PROJECT_NAME}
  cv_bridge::cv_bridge
  opencv_core
  opencv_imgcodecs
)
target_compile_definitions(pilotaro_drone_bt_nodes PRIVATE BT_PLUGIN_EXPORT)

# BT.CPP plugin with CallFlight/CallImaging, loaded by the mission runner
add_library(pilotaro_mission_bt_nodes SHARED
  src/${PROJECT_NAME}/bt_nodes/MissionNodes.cpp
)
target_include_directories(pilotaro_mission_bt_nodes PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)
target_link_libraries(pilotaro_mission_bt_nodes PUBLIC
  behaviortree_cpp::behaviortree_cpp
  easyfleet_bt_nodes::easyfleet_capability_bt_nodes
  ${pilotaro_easyfleet_interfaces_TARGETS}
)
target_compile_definitions(pilotaro_mission_bt_nodes PRIVATE BT_PLUGIN_EXPORT)

# BT.CPP plugin with the EasyNav transit (navigate_easynav.xml), loaded by the capabilities
# started by drone_capabilities_easynav.launch.py
add_library(pilotaro_easynav_bt_nodes SHARED
  src/${PROJECT_NAME}/bt_nodes/EasyNavNodes.cpp
)
target_link_libraries(pilotaro_easynav_bt_nodes PUBLIC
  ${PROJECT_NAME}
  easynav_system::easynav_system
)
target_compile_definitions(pilotaro_easynav_bt_nodes PRIVATE BT_PLUGIN_EXPORT)

# Makes the NavMap of the EasyNav transit (a plane below the cruise altitude) when
# drone_capabilities_easynav.launch.py starts
install(PROGRAMS scripts/make_plane_navmap.py DESTINATION lib/${PROJECT_NAME})

add_executable(pilotaro_robot_node src/pilotaro_robot_main.cpp)
target_link_libraries(pilotaro_robot_node ${PROJECT_NAME} ${lifecycle_msgs_TARGETS})

add_executable(pilotaro_mission_node src/pilotaro_mission_main.cpp)
target_link_libraries(pilotaro_mission_node rclcpp::rclcpp behaviortree_cpp::behaviortree_cpp)

install(
  DIRECTORY include/
  DESTINATION include/${PROJECT_NAME}
)

install(TARGETS
  ${PROJECT_NAME}
  pilotaro_drone_bt_nodes
  pilotaro_mission_bt_nodes
  pilotaro_easynav_bt_nodes
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(TARGETS
  pilotaro_robot_node
  pilotaro_mission_node
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY behavior_trees config launch
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_bt_trees test/test_bt_trees.cpp)
  target_link_libraries(test_bt_trees ${PROJECT_NAME})
  target_compile_definitions(test_bt_trees PRIVATE
    DRONE_BT_NODES="$<TARGET_FILE:pilotaro_drone_bt_nodes>"
    MISSION_BT_NODES="$<TARGET_FILE:pilotaro_mission_bt_nodes>"
    EASYNAV_BT_NODES="$<TARGET_FILE:pilotaro_easynav_bt_nodes>"
    TREES_DIR="${CMAKE_CURRENT_SOURCE_DIR}/behavior_trees")
endif()

ament_export_include_directories("include/${PROJECT_NAME}")
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(
  ament_index_cpp
  rclcpp
  rclcpp_action
  rclcpp_lifecycle
  behaviortree_cpp
  easyfleet_core
  easyfleet_interfaces
  pilotaro_easyfleet_interfaces
  std_msgs
  std_srvs
  nav_msgs
  geometry_msgs
  sensor_msgs
)
ament_package()
