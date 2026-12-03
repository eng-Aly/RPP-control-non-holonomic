#!/usr/bin/env python3

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
import os


def generate_launch_description():

    # -----------------------------
    # Pure Pursuit arguments
    # -----------------------------
    declare_params_file_cmd = DeclareLaunchArgument(
        'params_file',
        default_value=os.path.join(
            FindPackageShare('pure_pursuit_controller').find(
                'pure_pursuit_controller'),
            'config',
            'params.yaml'
        ),
        description='Full path to the ROS2 parameters file to use'
    )

    declare_use_sim_time_cmd = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use /clock if available'
    )

    params_file = LaunchConfiguration('params_file')
    use_sim_time = LaunchConfiguration('use_sim_time')


    sensor_fusion_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                FindPackageShare('sensor_fusion').find('sensor_fusion'),
                'launch',
                'ekf.launch.py'
            )
        )
    )

    # -----------------------------
    # Pure Pursuit Node
    # -----------------------------
    pure_pursuit_node = Node(
        package='pure_pursuit_controller',
        executable='pure_pursuit_node',
        name='pure_pursuit_node',
        output='screen',
        parameters=[
            params_file,
            {'use_sim_time': use_sim_time}
        ]
    )

    diff_inverse_node = Node(
        package='robot_kinematics_pkg',
        executable='diff_invers_r1',
        name='diff_invers_r1',
        output='screen'
    )

    return LaunchDescription([
        declare_params_file_cmd,
        declare_use_sim_time_cmd,

        sensor_fusion_launch,
        diff_inverse_node,
        pure_pursuit_node,
    ])