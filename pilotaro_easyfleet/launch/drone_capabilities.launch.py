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

from os import getcwd
from os.path import join

from ament_index_python.packages import get_package_prefix, get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():

    pkg_share = get_package_share_directory('pilotaro_easyfleet')
    config = join(pkg_share, 'config', 'x500')

    # Capabilities of one drone. The namespace is the robot id for EasyFleet and must be
    # the namespace of the pilotaro autopilot (robot_name of pilotaro_gazebo).
    robot = Node(
            package='pilotaro_easyfleet',
            executable='pilotaro_robot_node',
            namespace=LaunchConfiguration('robot'),
            output='screen',
            parameters=[
                join(config, 'robot_params.yaml'),
                join(config, 'capabilities_params.yaml'),
                {
                    'bt_plugins': [
                        join(get_package_prefix('pilotaro_easyfleet'), 'lib',
                             'libpilotaro_drone_bt_nodes.so'),
                    ],
                    'imaging.output_dir': LaunchConfiguration('output_dir'),
                },
            ],
        )

    ld = LaunchDescription()
    ld.add_action(DeclareLaunchArgument(
        'robot', default_value='x500', description='Robot namespace (EasyFleet robot id)'))
    ld.add_action(DeclareLaunchArgument(
        'output_dir', default_value=join(getcwd(), 'pilotaro_photos'),
        description='Folder for the pictures of the imaging capability'))
    ld.add_action(robot)
    return ld
