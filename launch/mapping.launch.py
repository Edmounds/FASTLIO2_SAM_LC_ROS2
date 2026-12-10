import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler, Shutdown
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('fastlio_ros2')
    rviz_arg = DeclareLaunchArgument('rviz', default_value='true')
    config_arg = DeclareLaunchArgument(
        'config',
        default_value=os.path.join(pkg_share, 'config', 'mapping.yaml'),
    )

    map_builder = Node(
        package='fastlio_ros2',
        executable='map_builder_node',
        name='map_builder_node',
        output='screen',
        parameters=[LaunchConfiguration('config')],
        on_exit=Shutdown(reason='Mapping stopped'),
        sigterm_timeout='15',
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', os.path.join(pkg_share, 'rviz', 'mapping.rviz')],
        condition=IfCondition(LaunchConfiguration('rviz')),
    )

    return LaunchDescription([
        rviz_arg,
        config_arg,
        RegisterEventHandler(OnProcessExit(target_action=rviz_node, on_exit=[Shutdown(reason='RViz2 closed')])),
        map_builder,
        rviz_node,
    ])
