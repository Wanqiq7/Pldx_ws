from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # Dual-Livox bringup. If a livox_frame static TF is added later, parent it
    # to body/gimbal. Do not hang livox_frame on base_link.
    return LaunchDescription(
        [
            DeclareLaunchArgument("chassis_enabled", default_value="true"),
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
                            "mixed_MID360_component.yaml",
                        ]
                    ),
                    "pointlio_params_file": PathJoinSubstitution(
                        [FindPackageShare("point_lio"), "config", "mid360.yaml"]
                    ),
                    "pointlio_imu_topic": "livox/imu_192_168_1_135",
                    "chassis_enabled": LaunchConfiguration("chassis_enabled"),
                    "use_intra_process": "true",
                    "container_name": "livox_pointlio_container",
                    "container_thread_num": LaunchConfiguration("container_thread_num"),
                    "log_level": "info",
                }.items(),
            )
        ]
    )
