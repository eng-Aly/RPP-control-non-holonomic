from launch import LaunchDescription
from launch.actions import ExecuteProcess, TimerAction


def generate_launch_description():

    micro_ros = ExecuteProcess(
        cmd=[
            'ros2', 'run', 'micro_ros_agent',
            'micro_ros_agent',
            'serial',
            '--dev', '/dev/ttyMovement'
        ],
        output='screen'
    )

    ekf = ExecuteProcess(
        cmd=[
            'ros2', 'launch',
            'sensor_fusion',
            'ekf.launch.py'
        ],
        output='screen'
    )

    camera = ExecuteProcess(
        cmd=[
            'ros2', 'run',
            'camera_drivers',
            'mono_publisher'
        ],
        output='screen'
    )

    lane = ExecuteProcess(
        cmd=[
            'ros2', 'launch',
            'lane_centralization_params',
            'Lane_Centralization.launch.py'
        ],
        output='screen'
    )

    pure_pursuit = ExecuteProcess(
        cmd=[
            'ros2', 'run',
            'pure_pursuit_controller',
            'pure_pursuit_node'
        ],
        output='screen'
    )

    kinematics = ExecuteProcess(
        cmd=[
            'ros2', 'run',
            'robot_kinematics_pkg',
            'diff_invers_r1'
        ],
        output='screen'
    )

    return LaunchDescription([

        # Start immediately
        micro_ros,

        # Wait 3 seconds
        TimerAction(
            period=1.0,
            actions=[ekf]
        ),

        # Wait 5 seconds
        TimerAction(
            period=1.0,
            actions=[camera]
        ),

        # Wait 8 seconds
        TimerAction(
            period=6.0,
            actions=[lane]
        ),

        # Wait 11 seconds
        # TimerAction(
            # period=11.0,
            # actions=[pure_pursuit]
        # ),


        # Wait 14 seconds
        TimerAction(
            period=14.0,
            actions=[kinematics]
        ),
    ])