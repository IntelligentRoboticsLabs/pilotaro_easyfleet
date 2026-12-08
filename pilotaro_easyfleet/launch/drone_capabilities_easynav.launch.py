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

"""
Capabilities of the drone with EasyNav as the navigation backend (option B), at low altitude.

The same capabilities as drone_capabilities.launch.py (flight, navigation, imaging), but the
navigation runs behavior_trees/navigate_easynav.xml with the low altitude mission of
config/x500/capabilities_easynav_params.yaml: the drone climbs or descends in place to the
cruise altitude (10 m over the ground), EasyNav plans and controls the transit through the
town avoiding what the Ouster lidar sees, pilotaro flies it in OFFBOARD mode with velocity
setpoints (offboard/twist), and then it climbs to the waypoint (50 m over each victim). Run
the mission with behavior_trees/disaster_photo_mission_easynav.xml (mission.launch.py
mission_tree:=...).

EasyNav runs in the robot namespace with config/x500/easynav_params.yaml. Its NavMap is the
plane `plane_clearance` metres below the cruise altitude, made here when the launch starts
(scripts/make_plane_navmap.py), so changing the cruise altitude (in the parameters or with
cruise_altitude:=) is enough. The map is kept in $ROS_HOME/pilotaro_easyfleet (~/.ros by
default) as the package pilotaro_easyfleet_maps of an ament prefix of its own, where the
maps manager of EasyNav finds it; a plane already made is reused.
"""

import os
from os import getcwd
from os.path import join
import subprocess
import sys

from ament_index_python.packages import get_package_prefix, get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

import yaml

MAPS_PACKAGE = 'pilotaro_easyfleet_maps'


def cruise_altitude_of(params_file):
    """navigation.cruise_altitude of a parameters file of the capabilities."""
    for entry in yaml.safe_load(open(params_file)).values():
        navigation = entry.get('ros__parameters', {}).get('navigation', {})
        if 'cruise_altitude' in navigation:
            return float(navigation['cruise_altitude'])
    raise RuntimeError(f'no navigation.cruise_altitude in {params_file}')


def plane_navmap(robot, z):
    """Path of the NavMap of the plane at z in the frame <robot>/odom, made if it is new."""
    ros_home = os.environ.get('ROS_HOME', os.path.expanduser('~/.ros'))
    prefix = join(ros_home, 'pilotaro_easyfleet', 'prefix')
    marker = join(prefix, 'share', 'ament_index', 'resource_index', 'packages', MAPS_PACKAGE)
    os.makedirs(os.path.dirname(marker), exist_ok=True)
    open(marker, 'a').close()
    relative = join('maps', f'plane_{robot.replace("/", "_")}_z{z:.2f}.navmap')
    path = join(prefix, 'share', MAPS_PACKAGE, relative)
    if not os.path.exists(path):
        script = join(get_package_prefix('pilotaro_easyfleet'), 'lib', 'pilotaro_easyfleet',
                      'make_plane_navmap.py')
        subprocess.run([sys.executable, script, '--output', path, '--z', f'{z:.3f}',
                        '--frame', f'{robot}/odom'], check=True)
    return prefix, relative


def launch_setup(context):
    pkg_share = get_package_share_directory('pilotaro_easyfleet')
    pkg_lib = join(get_package_prefix('pilotaro_easyfleet'), 'lib')
    config = join(pkg_share, 'config', 'x500')
    robot = LaunchConfiguration('robot').perform(context).strip('/')
    mission_params = join(config, 'capabilities_easynav_params.yaml')

    cruise = LaunchConfiguration('cruise_altitude').perform(context)
    cruise = float(cruise) if cruise else cruise_altitude_of(mission_params)
    clearance = float(LaunchConfiguration('plane_clearance').perform(context))
    prefix, navmap_file = plane_navmap(robot, cruise - clearance)

    # Capabilities of one drone. The namespace is the robot id for EasyFleet and must be
    # the namespace of the pilotaro autopilot (robot_name of pilotaro_gazebo) and of EasyNav.
    capabilities = Node(
            package='pilotaro_easyfleet',
            executable='pilotaro_robot_node',
            namespace=robot,
            output='screen',
            parameters=[
                join(config, 'robot_params.yaml'),
                join(config, 'capabilities_params.yaml'),
                mission_params,
                {
                    'bt_plugins': [
                        join(pkg_lib, 'libpilotaro_drone_bt_nodes.so'),
                        join(pkg_lib, 'libpilotaro_easynav_bt_nodes.so'),
                    ],
                    'navigation.tree': 'behavior_trees/navigate_easynav.xml',
                    'navigation.cruise_altitude': cruise,
                    'imaging.output_dir': LaunchConfiguration('output_dir'),
                },
            ],
        )

    # EasyNav: the planner and controller of the transit. Its cmd_vel is read by the
    # EasyNavTransit node of the navigation tree. The NavMap is the plane made above, found
    # through the ament prefix of the maps.
    navmap_params = join(os.path.dirname(prefix), f'navmap_{robot.replace("/", "_")}.yaml')
    with open(navmap_params, 'w') as f:
        yaml.safe_dump({'/**/maps_manager_node': {'ros__parameters': {'navmap': {
            'package': MAPS_PACKAGE, 'navmap_path_file': navmap_file}}}}, f)
    easynav = Node(
            package='easynav_system',
            executable='system_main',
            namespace=robot,
            output='screen',
            parameters=[LaunchConfiguration('easynav_params'), navmap_params],
            additional_env={'AMENT_PREFIX_PATH': prefix + os.pathsep +
                            os.environ.get('AMENT_PREFIX_PATH', '')},
        )

    # TF odom -> base_link of the ground truth, which the OdometryPublisher of the vehicle
    # publishes in Gazebo (/model/<robot>/pose). EasyNav needs it to bring the lidar cloud to
    # its map frame (the odometry frame); nothing else publishes it.
    tf_bridge = Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='easynav_tf_bridge',
            namespace=robot,
            output='screen',
            arguments=[f'/model/{robot}/pose@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V'],
            remappings=[(f'/model/{robot}/pose', '/tf')],
            parameters=[{'use_sim_time': True}],
        )

    return [capabilities, easynav, tf_bridge]


def generate_launch_description():
    ld = LaunchDescription()
    ld.add_action(DeclareLaunchArgument(
        'robot', default_value='x500', description='Robot namespace (EasyFleet robot id)'))
    ld.add_action(DeclareLaunchArgument(
        'output_dir', default_value=join(getcwd(), 'pilotaro_photos'),
        description='Folder for the pictures of the imaging capability'))
    ld.add_action(DeclareLaunchArgument(
        'easynav_params',
        default_value=join(get_package_share_directory('pilotaro_easyfleet'), 'config', 'x500',
                           'easynav_params.yaml'),
        description='EasyNav parameters'))
    ld.add_action(DeclareLaunchArgument(
        'cruise_altitude', default_value='',
        description='Absolute z of the transit [m]; empty: navigation.cruise_altitude of '
                    'config/x500/capabilities_easynav_params.yaml'))
    ld.add_action(DeclareLaunchArgument(
        'plane_clearance', default_value='2.5',
        description='The NavMap plane is this much below the cruise altitude [m]: what the '
                    'lidar sees above it is an obstacle'))
    ld.add_action(OpaqueFunction(function=launch_setup))
    return ld
