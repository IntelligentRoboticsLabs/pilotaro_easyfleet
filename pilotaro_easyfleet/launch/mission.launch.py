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

from os.path import join

from ament_index_python.packages import get_package_prefix, get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():

    pkg_share = get_package_share_directory('pilotaro_easyfleet')

    mission = Node(
            package='pilotaro_easyfleet',
            executable='pilotaro_mission_node',
            output='screen',
            parameters=[{
                'mission_tree': LaunchConfiguration('mission_tree'),
                'robot': LaunchConfiguration('robot'),
                'bt_plugins': [
                    join(get_package_prefix('easyfleet_bt_nodes'), 'lib',
                         'libeasyfleet_capability_bt_nodes.so'),
                    join(get_package_prefix('pilotaro_easyfleet'), 'lib',
                         'libpilotaro_mission_bt_nodes.so'),
                ],
            }],
        )

    ld = LaunchDescription()
    ld.add_action(DeclareLaunchArgument(
        'robot', default_value='x500', description='Robot whose capabilities are called'))
    ld.add_action(DeclareLaunchArgument(
        'mission_tree',
        default_value=join(pkg_share, 'behavior_trees', 'disaster_photo_mission.xml'),
        description='Mission behavior tree'))
    ld.add_action(mission)
    return ld
