from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import LoadComposableNodes
from launch_ros.descriptions import ComposableNode
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    container_name = LaunchConfiguration("container_name")
    return LaunchDescription(
        [
            DeclareLaunchArgument("chassis_enabled", default_value="true"),
            DeclareLaunchArgument("container_name", default_value="livox_pointlio_container"),
            DeclareLaunchArgument("container_thread_num", default_value="4"),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution(
                        [
                            FindPackageShare("point_lio"),
                            "launch",
                            "livox_pointlio_intra_process.launch.py",
                        ]
                    )
                ),
                launch_arguments={
                    "driver_params_file": PathJoinSubstitution(
                        [
                            FindPackageShare("livox_ros_driver2"),
                            "config",
                            "single_MID360_component.yaml",
                        ]
                    ),
                    "pointlio_params_file": PathJoinSubstitution(
                        [FindPackageShare("point_lio"), "config", "mid360.yaml"]
                    ),
                    "pointlio_imu_topic": "livox/imu",
                    "chassis_enabled": LaunchConfiguration("chassis_enabled"),
                    "use_intra_process": "true",
                    "container_name": container_name,
                    "container_thread_num": LaunchConfiguration("container_thread_num"),
                    "log_level": "info",
                }.items(),
            ),
            LoadComposableNodes(
                target_container=container_name,
                composable_node_descriptions=[
                    ComposableNode(
                        package="tf2_ros",
                        plugin="tf2_ros::StaticTransformBroadcasterNode",
                        name="static_tf_body_to_livox_frame",
                        parameters=[
                            {
                                "frame_id": "body",
                                "child_frame_id": "livox_frame",
                                "translation.x": -0.011,
                                "translation.y": -0.02329,
                                "translation.z": 0.04412,
                                "rotation.x": 0.0,
                                "rotation.y": 0.0,
                                "rotation.z": 0.0,
                                "rotation.w": 1.0,
                            }
                        ],
                    )
                ],
            ),
        ]
    )
