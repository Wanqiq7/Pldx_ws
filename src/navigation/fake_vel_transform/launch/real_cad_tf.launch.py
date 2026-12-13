from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package="fake_vel_transform",
            executable="fake_vel_transform_node",
            name="fake_vel_transform",
            output="screen",
            parameters=[{
                "body_to_base_x": 0.156997355512,
                "body_to_base_y": 0.063558859425,
                "body_to_base_z": -0.144645077096,
                "body_to_base_roll": -0.481689759455,
                "body_to_base_pitch": -0.448317939469,
                "body_to_base_yaw": 0.0,
            }],
        ),
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="cad_lidar_yaw_mount_tf",
            arguments=[
                "--z", "0.055", "--yaw", "-0.785398163397",
                "--frame-id", "base_link", "--child-frame-id", "lidar_yaw_mount",
            ],
        ),
    ])
