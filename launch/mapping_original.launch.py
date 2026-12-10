import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler, Shutdown
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_share = get_package_share_directory('fastlio_ros2')
    rviz_arg = DeclareLaunchArgument('rviz', default_value='true')
    map_arg = DeclareLaunchArgument('save_path', default_value='/tmp/final_map.pcd')
    lidar_arg = DeclareLaunchArgument('livox_topic', default_value='/livox/lidar')
    imu_arg = DeclareLaunchArgument('imu_topic', default_value='/livox/imu')

    map_builder = Node(
        package='fastlio_ros2',
        executable='map_builder_node',
        name='map_builder_node',
        output='screen',
        parameters=[
            os.path.join(pkg_share, 'config', 'mapping_original.yaml'),
            {
                'autosave.save_path': ParameterValue(LaunchConfiguration('save_path'), value_type=str),
                'livox_topic': ParameterValue(LaunchConfiguration('livox_topic'), value_type=str),
                'imu_topic': ParameterValue(LaunchConfiguration('imu_topic'), value_type=str),
            },
        ],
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
        map_arg,
        lidar_arg,
        imu_arg,
        RegisterEventHandler(OnProcessExit(target_action=rviz_node, on_exit=[Shutdown(reason='RViz2 closed')])),
        map_builder,
        rviz_node,
    ])
