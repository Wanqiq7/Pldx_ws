import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    OpaqueFunction,
    SetEnvironmentVariable,
)
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _as_bool(value: str) -> bool:
    return value.strip().lower() in ('1', 'true', 'yes', 'on')


def _launch_setup(context):
    namespace = LaunchConfiguration('namespace').perform(context).strip()
    use_sim_time = _as_bool(LaunchConfiguration('use_sim_time').perform(context))
    autostart = _as_bool(LaunchConfiguration('autostart').perform(context))
    params_file = LaunchConfiguration('params_file').perform(context).strip()
    map_yaml = LaunchConfiguration('map').perform(context).strip()
    controller_odom_topic = LaunchConfiguration('controller_odom_topic').perform(context).strip()
    use_respawn = _as_bool(LaunchConfiguration('use_respawn').perform(context))
    log_level = LaunchConfiguration('log_level').perform(context).strip()

    remappings = [('/tf', 'tf'), ('/tf_static', 'tf_static')]
    if controller_odom_topic and controller_odom_topic != '/chassis/odom':
        remappings.append(('/chassis/odom', controller_odom_topic))

    param_overrides = {
        'use_sim_time': use_sim_time,
        'autostart': autostart,
    }
    if map_yaml:
        param_overrides['prior_map.yaml_filename'] = map_yaml
        param_overrides['planner.rog_map.projection.prior_map.yaml_path'] = map_yaml
        param_overrides['planner.rog_map.projection.prior_map.pgm_path'] = ''

    parameters = []
    if params_file:
        parameters.append(params_file)
    parameters.append(param_overrides)

    return [
        Node(
            package='navi2',
            executable='nav_executor',
            name='nav_executor',
            namespace=namespace,
            output='screen',
            respawn=use_respawn,
            respawn_delay=2.0,
            parameters=parameters,
            arguments=['--ros-args', '--log-level', log_level],
            remappings=remappings,
        )
    ]


def generate_launch_description():
    navi2_dir = get_package_share_directory('navi2')

    return LaunchDescription([
        SetEnvironmentVariable('RCUTILS_LOGGING_BUFFERED_STREAM', '1'),
        DeclareLaunchArgument(
            'namespace',
            default_value='',
            description='Top-level namespace',
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use simulation clock if true',
        ),
        DeclareLaunchArgument(
            'map',
            default_value='',
            description='Optional override path to prior map YAML file',
        ),
        DeclareLaunchArgument(
            'params_file',
            default_value=os.path.join(navi2_dir, 'params', 'sentry1.yaml'),
            description='Full path to the standalone nav_executor parameters file',
        ),
        DeclareLaunchArgument(
            'autostart',
            default_value='true',
            description='Automatically activate nav_executor after configure',
        ),
        DeclareLaunchArgument(
            'controller_odom_topic',
            default_value='/chassis/odom',
            description='Physical chassis odometry topic for controller state',
        ),
        DeclareLaunchArgument(
            'use_respawn',
            default_value='False',
            description='Whether to respawn nav_executor if it exits unexpectedly',
        ),
        DeclareLaunchArgument(
            'log_level',
            default_value='info',
            description='ROS log level for nav_executor',
        ),
        # Compatibility arguments preserved for existing callers.
        DeclareLaunchArgument('model', default_value='omni'),
        DeclareLaunchArgument('use_composition', default_value='False'),
        DeclareLaunchArgument('container_name', default_value=''),
        DeclareLaunchArgument('planner_container_name', default_value=''),
        DeclareLaunchArgument('use_velocity_smoother', default_value='False'),
        OpaqueFunction(function=_launch_setup),
    ])
