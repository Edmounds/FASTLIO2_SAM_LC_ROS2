import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    output_arg = DeclareLaunchArgument(
        'output_path',
        default_value=os.path.join(os.path.expanduser('~'), 'pose_log.txt'),
    )

    pose_logger = Node(
        package='fastlio_ros2',
        executable='pose_logger_node',
        name='pose_logger_node',
        output='screen',
        parameters=[{'output_path': LaunchConfiguration('output_path')}],
    )

    return LaunchDescription([output_arg, pose_logger])
