#!/usr/bin/env python3
import math
import os
import signal
import subprocess
import time

os.environ['ROS_DOMAIN_ID'] = str(100 + os.getpid() % 100)
os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'

import rclpy
from geometry_msgs.msg import TransformStamped
from tf2_ros import Buffer, StaticTransformBroadcaster, TransformBroadcaster, TransformException
from tf2_ros import TransformListener


def near(actual, expected):
    assert all(abs(value - target) < 1e-6 for value, target in zip(actual, expected)), (
        actual, expected)


def main():
    rclpy.init()
    node = rclpy.create_node('check_real_cad_tf')
    buffer = Buffer()
    listener = TransformListener(buffer, node)
    static_broadcaster = StaticTransformBroadcaster(node)
    broadcaster = TransformBroadcaster(node)
    process = subprocess.Popen(
        ['ros2', 'launch', 'fake_vel_transform', 'real_cad_tf.launch.py'], start_new_session=True)
    try:
        lidar = TransformStamped()
        lidar.header.frame_id = 'body'
        lidar.child_frame_id = 'livox_frame'
        lidar.transform.translation.x = -0.011
        lidar.transform.translation.y = -0.02329
        lidar.transform.translation.z = 0.04412
        lidar.transform.rotation.w = 1.0
        static_broadcaster.sendTransform(lidar)

        odom = TransformStamped()
        odom.header.frame_id = 'camera_init'
        odom.child_frame_id = 'body'
        scan_x, scan_y, scan_z, scan_w = (
            0.2325556889487, 0.2158705532257, 0.0530204770098, 0.9468403164237)
        cos_half = math.cos(math.pi / 4)
        sin_half = math.sin(math.pi / 4)
        odom.transform.rotation.x = cos_half * scan_x - sin_half * scan_y
        odom.transform.rotation.y = cos_half * scan_y + sin_half * scan_x
        odom.transform.rotation.z = cos_half * scan_z + sin_half * scan_w
        odom.transform.rotation.w = cos_half * scan_w - sin_half * scan_z

        deadline = time.monotonic() + 10
        last_error = None
        while time.monotonic() < deadline:
            assert process.poll() is None, 'CAD TF launch exited'
            odom.header.stamp = node.get_clock().now().to_msg()
            broadcaster.sendTransform(odom)
            rclpy.spin_once(node, timeout_sec=0.05)
            try:
                mount = buffer.lookup_transform('lidar_yaw_mount', 'livox_frame', rclpy.time.Time())
                xyz = mount.transform.translation
                near((xyz.x, xyz.y, xyz.z), (0.08480694, -0.18320106, 0.12005212))
                mount_rotation = mount.transform.rotation
                near((mount_rotation.x, mount_rotation.y, mount_rotation.z, mount_rotation.w),
                     (0.132243356934, 0.288433595060, 0.411324635704, 0.854476330773))
                base = buffer.lookup_transform('camera_init', 'base_link', rclpy.time.Time())
                base_rotation = base.transform.rotation
                near((base_rotation.x, base_rotation.y, base_rotation.z, base_rotation.w),
                     (0.0, 0.0, sin_half, cos_half))
                fake = buffer.lookup_transform('camera_init', 'base_link_fake', rclpy.time.Time())
                rotation = fake.transform.rotation
                near((rotation.x, rotation.y, rotation.z, rotation.w), (0.0, 0.0, 0.0, 1.0))
                return
            except (AssertionError, TransformException) as error:
                last_error = error
        raise AssertionError(f'CAD TF did not converge: {last_error}')
    finally:
        if process.poll() is None:
            process.send_signal(signal.SIGINT)
        try:
            process.wait(timeout=10)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait()
        listener.unregister()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
