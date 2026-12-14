import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    package_share = get_package_share_directory('track3_pid_controller')
    params_file = os.path.join(package_share, 'config', 'pid_track3_v5_2.yaml')
    waypoint_file = os.path.join(
        package_share, 'waypoints', 'Track3_FBX_Corrected_Velocity_Profile.csv'
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_standalone_tf',
            default_value='false',
            description=(
                'Start the optional IPS/IMU TF broadcaster. Keep false when the '
                'active AutoDRIVE bridge already publishes map -> f1tenth_1.'
            ),
        ),
        Node(
            package='track3_pid_controller',
            executable='pid_controller_node',
            name='pid_controller_node',
            output='screen',
            parameters=[params_file, {'path_csv': waypoint_file}],
        ),
        Node(
            package='track3_pid_controller',
            executable='track3_tf_broadcaster',
            name='track3_tf_broadcaster',
            output='screen',
            condition=IfCondition(LaunchConfiguration('use_standalone_tf')),
        ),
    ])
