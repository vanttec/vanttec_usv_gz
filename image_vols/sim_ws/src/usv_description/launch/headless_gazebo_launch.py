# Copyright 2019 Open Source Robotics Foundation, Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch_ros.parameter_descriptions import ParameterValue
from launch.actions import IncludeLaunchDescription
from launch.actions import ExecuteProcess
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution

from launch_ros.actions import Node


def generate_launch_description():

    pkg_usv_description = get_package_share_directory('usv_description')
    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')

    # Launch Gazebo with command
    #  Useful if user has different versions of Gazebo
    # world:=vision_course.sdf loads the vision test course
    world_arg = DeclareLaunchArgument('world', default_value='waves.sdf')
    # bridge:=bridge_vision_config.yaml for the vision simulation (raw sensors on /sim/*, /clock)
    bridge_arg = DeclareLaunchArgument('bridge', default_value='bridge_config.yaml')
    world_path = PathJoinSubstitution(
        [pkg_usv_description, 'worlds', LaunchConfiguration('world')])
    gz_sim = ExecuteProcess(
        cmd=['gz', 'sim', '-v', '4', '-rs', '--headless-rendering', world_path],
        output='screen',
        additional_env={
            'GZ_IP': '127.0.0.1'
        }
    )

    # Custom Bridge
    # custom_bridge = Node(
    #    package='usv_description',
    #    executable='custom_bridge',
    #    additional_env={
    #            'GZ_IP': '127.0.0.1',
    #        }
    # )

    usv_launchfile = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(os.path.dirname(os.path.realpath(__file__)),
                         'usv_joy_teleop_launch.py')
        ])
    )

    # RViz
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', os.path.join(pkg_usv_description, 'rviz', 'gz.rviz')],
        condition=IfCondition(LaunchConfiguration('rviz'))
    )

    # # Launch Gazebo with ros_gz_sim
    # #  Uncomment package in package.xml
    # pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')
    # gz_args = ['sim', '-v 4 -r']
    # gz_args.append('../worlds/nbpark_custom.sdf')

    # gz_sim = IncludeLaunchDescription(
    #     PythonLaunchDescriptionSource(
    #         os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')),
    #     launch_arguments={'gz_args': ' '.join(gz_args)}.items(),
    # )

    # Bridge
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        output='screen',
        additional_env={
            'GZ_IP': '127.0.0.1',
        },
        parameters=[{
            'config_file': PathJoinSubstitution(
                [pkg_usv_description, 'config', LaunchConfiguration('bridge')])
        }]
    )
    
    quat_converter = Node(
        package='usv_description',
        executable='quat_conversion_node',
        output='screen',
        parameters=[{
            'ins_noise': ParameterValue(LaunchConfiguration('ins_noise'), value_type=bool)
        }],
    )

    

    cam_world_tf = Node(package="tf2_ros",
                        executable="static_transform_publisher",
                        arguments=["0", "0", "0", "0", "0", "0",
                                   "usv", "vtec_s4/base_link/rgbd_camera"],
                        )

    return LaunchDescription([
        world_arg,
        bridge_arg,
        gz_sim,
        # custom_bridge,
        # usv_launchfile,
        bridge,
        DeclareLaunchArgument(
            'ins_noise', default_value='false',
            description='true: slow INS drift (position and heading). false: the old white noise.'),
        quat_converter,
        # rviz,
        # cam_world_tf,
    ])


'''
# Lidar Frame
vtec_s4/base_link/gpu_lidar
'''
