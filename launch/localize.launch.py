import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('fastlio_ros2')
    rviz_arg = DeclareLaunchArgument('rviz', default_value='true')
    config_arg = DeclareLaunchArgument(
        'config',
        default_value=os.path.join(pkg_share, 'config', 'localize.yaml'),
    )

    localizer = Node(
        package='fastlio_ros2',
        executable='localizer_node',
        name='localizer_node',
        output='screen',
        parameters=[LaunchConfiguration('config')],
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', os.path.join(pkg_share, 'rviz', 'localize.rviz')],
        condition=IfCondition(LaunchConfiguration('rviz')),
    )

    return LaunchDescription([rviz_arg, config_arg, localizer, rviz_node])
