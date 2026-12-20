import os

import launch
from ament_index_python.packages import get_package_share_directory
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _as_bool(value: str) -> bool:
    return value.strip().lower() in ('1', 'true', 'yes', 'on')


def _launch_setup(context, navi2_dir):
    namespace = LaunchConfiguration('namespace')
    use_sim_time = LaunchConfiguration('use_sim_time')
    map_yaml_path = LaunchConfiguration('map')
    params_file = LaunchConfiguration('params_file')
    autostart = LaunchConfiguration('autostart')
    use_rviz = LaunchConfiguration('use_rviz')
    use_respawn = LaunchConfiguration('use_respawn')
    log_level = LaunchConfiguration('log_level')
    controller_odom_topic = LaunchConfiguration('controller_odom_topic')

    use_sim_time_bool = _as_bool(use_sim_time.perform(context))

    # 静态TF: map -> minimap
    # 红方使用全 0 (x=0.3, y=0.0, yaw=0.0)，蓝方使用 (x=28.7, y=15.0, yaw=3.14)
    minimap_x, minimap_y, minimap_z, minimap_yaw = 28.7, 15.0, 0.0, 3.14

    rviz_config_dir = os.path.join(navi2_dir, 'config', 'our.rviz')
    return [
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='static_tf_map_to_minimap',
            arguments=[
                '--x', str(minimap_x),
                '--y', str(minimap_y),
                '--z', str(minimap_z),
                '--yaw', str(minimap_yaw),
                '--pitch', '0',
                '--roll', '0',
                '--frame-id', 'map',
                '--child-frame-id', 'minimap',
            ],
            parameters=[{'use_sim_time': use_sim_time_bool}],
            output='screen',
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(navi2_dir, 'launch', 'navigation_launch.py')
            ),
            launch_arguments={
                'namespace': namespace,
                'use_sim_time': use_sim_time,
                'map': map_yaml_path,
                'autostart': autostart,
                'params_file': params_file,
                'controller_odom_topic': controller_odom_topic,
                'use_respawn': use_respawn,
                'log_level': log_level,
            }.items(),
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            condition=IfCondition(use_rviz),
            arguments=['-d', rviz_config_dir],
            parameters=[{'use_sim_time': use_sim_time_bool}],
            output='screen',
        ),
    ]


def generate_launch_description():
    navi2_dir = get_package_share_directory('navi2')

    return launch.LaunchDescription([
        SetEnvironmentVariable('RCUTILS_LOGGING_BUFFERED_STREAM', '1'),
        DeclareLaunchArgument(
            'namespace',
            default_value='',
            description='Top-level namespace',
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='False',
            description='Use simulation clock if true',
        ),
        DeclareLaunchArgument(
            'map',
            default_value=os.path.join(navi2_dir, 'maps', '2026/output.yaml'),
            description='Full path to prior map YAML file to load',
        ),
        DeclareLaunchArgument(
            'params_file',
            default_value=os.path.join(navi2_dir, 'params', 'sentry1.yaml'),
            description='Full path to param file to load',
        ),
        DeclareLaunchArgument(
            'autostart',
            default_value='True',
            description='Automatically activate nav_executor after configure',
        ),
        DeclareLaunchArgument(
            'use_rviz',
            default_value='True',
            description='Whether to start RViz',
        ),
        DeclareLaunchArgument(
            'use_respawn',
            default_value='False',
            description='Whether to respawn nav_executor if it crashes',
        ),
        DeclareLaunchArgument(
            'log_level',
            default_value='info',
            description='Log level for nav_executor',
        ),
        DeclareLaunchArgument(
            'controller_odom_topic',
            default_value='/chassis/odom',
            description='Physical chassis odometry for controller state',
        ),
        # Compatibility arguments preserved for existing callers.
        DeclareLaunchArgument('use_composition', default_value='False'),
        DeclareLaunchArgument('container_name', default_value=''),
        DeclareLaunchArgument('container_executable', default_value=''),
        DeclareLaunchArgument('planner_container_name', default_value=''),
        DeclareLaunchArgument('use_amcl', default_value='False'),
        DeclareLaunchArgument('use_velocity_smoother', default_value='False'),
        OpaqueFunction(function=_launch_setup, args=[navi2_dir]),
    ])
