"""Verify the existing LIO output interface against independent motion truth."""
import os
os.environ['ROS_DOMAIN_ID'] = str(110 + os.getpid() % 80)
os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
import signal
import subprocess
import tempfile
import time
import unittest
from pathlib import Path
import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from ros_interfaces.msg import YawJointState
from scipy.spatial.transform import Rotation as R
import yaml


class ChassisFixture(unittest.TestCase):
    def setUp(self):
        rclpy.init()
        self.node = rclpy.create_node('chassis_contract_test')
        self.imu_pub = self.node.create_publisher(Odometry, '/chassis/test/imu', 5000)
        self.joint_pub = self.node.create_publisher(YawJointState, '/sentry/yaw_joint_state', 200)
        self.outputs, self.raw = {}, {}
        self.node.create_subscription(Odometry, '/chassis/odom',
                                      lambda msg: self.outputs.update({self.key(msg): msg}), 5000)
        self.node.create_subscription(Odometry, '/aft_mapped_to_init',
                                      lambda msg: self.raw.update({self.key(msg): msg}), 5000)
        self.process = None
        self.tmp = tempfile.TemporaryDirectory()

    def tearDown(self):
        if self.process is not None and self.process.poll() is None:
            os.killpg(self.process.pid, signal.SIGINT)
            try:
                self.process.wait(timeout=10)
            except subprocess.TimeoutExpired:
                os.killpg(self.process.pid, signal.SIGKILL)
                self.process.wait()
        self.node.destroy_node()
        rclpy.shutdown()
        self.tmp.cleanup()

    @staticmethod
    def key(msg):
        return msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec

    def wait(self, predicate, timeout=5.):
        deadline = time.monotonic() + timeout
        while not predicate():
            self.assertLess(time.monotonic(), deadline, 'ROS output deadline')
            if self.process is not None:
                self.assertIsNone(self.process.poll(), 'output probe exited')
            rclpy.spin_once(self.node, timeout_sec=.005)

    def drain(self, duration=.05):
        deadline = time.monotonic() + duration
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=.002)

    def start(self, geometry=None, enabled=True):
        params = {'chassis': {'enabled': enabled, 'publish_tf': False, **(geometry or {})}}
        config = Path(self.tmp.name) / 'geometry.yaml'
        config.write_text(yaml.safe_dump({'/**': {'ros__parameters': params}}))
        self.process = subprocess.Popen(
            ['ros2', 'run', 'point_lio', 'chassis_output_probe', '--ros-args',
             '--params-file', str(config)], start_new_session=True)
        self.wait(lambda: self.imu_pub.get_subscription_count() == 1)
        if enabled:
            self.wait(lambda: self.joint_pub.get_subscription_count() == 1)
        self.drain(.15)

    def joint(self, stamp, angle=0., velocity=0.):
        msg = YawJointState()
        msg.header.stamp = rclpy.time.Time(nanoseconds=stamp).to_msg()
        msg.header.frame_id, msg.child_frame_id = 'base_link', 'lidar_yaw_mount'
        msg.angle, msg.velocity = float(angle), float(velocity)
        self.joint_pub.publish(msg)

    def imu(self, stamp, position=(0., 0., 0.), rotation=None,
            linear=(0., 0., 0.), angular=(0., 0., 0.)):
        msg = Odometry()
        msg.header.stamp = rclpy.time.Time(nanoseconds=stamp).to_msg()
        msg.header.frame_id, msg.child_frame_id = 'camera_init', 'body'
        msg.pose.pose.position.x, msg.pose.pose.position.y, msg.pose.pose.position.z = map(float, position)
        quat = R.identity().as_quat() if rotation is None else rotation.as_quat()
        (msg.pose.pose.orientation.x, msg.pose.pose.orientation.y,
         msg.pose.pose.orientation.z, msg.pose.pose.orientation.w) = map(float, quat)
        msg.twist.twist.linear.x, msg.twist.twist.linear.y, msg.twist.twist.linear.z = map(float, linear)
        msg.twist.twist.angular.x, msg.twist.twist.angular.y, msg.twist.twist.angular.z = map(float, angular)
        self.imu_pub.publish(msg)
        return msg


class KinematicsTest(ChassisFixture):
    def test_lidar_thirty_degrees_chassis_zero(self):
        self.start()
        stamp = 100_000_000_000
        self.joint(stamp, np.pi / 6, 2.)
        original = self.imu(stamp, rotation=R.from_euler('z', np.pi / 6), angular=(0., 0., 2.))
        self.wait(lambda: stamp in self.outputs and stamp in self.raw)
        self.assertEqual(self.raw[stamp], original)
        output = self.outputs[stamp]
        q = output.pose.pose.orientation
        np.testing.assert_allclose(R.from_quat([q.x, q.y, q.z, q.w]).as_matrix(), np.eye(3), atol=1e-12)
        self.assertEqual(output.child_frame_id, 'base_link')
        self.assertAlmostEqual(output.twist.twist.angular.z, 0., delta=1e-12)

    def test_offset_tilt_and_simultaneous_motion_against_pose_difference(self):
        geometry = dict(pivot_xyz=[.2, -.1, .3], axis_rpy=[.1, -.2, .3],
                        mount_to_imu_xyz=[.12, -.24, .08], mount_to_imu_rpy=[.4, -.3, .2],
                        joint_zero=.17, joint_direction=-1.)
        self.start(geometry)
        for index, (base_rate, joint_rate) in enumerate([(0., 1.2), (.8, 0.), (.8, 1.2)]):
            def forward(t):
                base = R.from_euler('xyz', [.13, -.11, base_rate * t])
                mount = base * R.from_euler('xyz', geometry['axis_rpy']) * R.from_euler('z', -joint_rate*t+.17)
                position = (np.array([.3*t, -.1*t, .2]) + base.apply(geometry['pivot_xyz'])
                            + mount.apply(geometry['mount_to_imu_xyz']))
                return position, mount * R.from_euler('xyz', geometry['mount_to_imu_rpy'])
            t, h = .6, 1e-5
            position, rotation = forward(t)
            pm, rm = forward(t-h)
            pp, rp = forward(t+h)
            stamp = (100 + index) * 10**9
            self.joint(stamp, joint_rate*t, joint_rate)
            self.imu(stamp, position, rotation, rotation.inv().apply((pp-pm)/(2*h)),
                     rotation.inv().apply((rp*rm.inv()).as_rotvec()/(2*h)))
            self.wait(lambda: stamp in self.outputs)
            result = self.outputs[stamp]
            p, q = result.pose.pose.position, result.pose.pose.orientation
            v, w = result.twist.twist.linear, result.twist.twist.angular
            base = R.from_euler('xyz', [.13, -.11, base_rate*t])
            np.testing.assert_allclose([p.x, p.y, p.z], [.18, -.06, .2], atol=1e-9)
            self.assertLess((R.from_quat([q.x, q.y, q.z, q.w])*base.inv()).magnitude(), 1e-9)
            np.testing.assert_allclose(base.apply([v.x, v.y, v.z]), [.3, -.1, 0.], atol=1e-8)
            np.testing.assert_allclose(base.apply([w.x, w.y, w.z]), [0., 0., base_rate], atol=1e-8)

    def test_disabled_output_keeps_raw_odometry(self):
        self.start(enabled=False)
        stamp = 100_000_000_000
        original = self.imu(stamp, position=(1., 2., 3.))
        self.wait(lambda: stamp in self.raw)
        self.assertEqual(self.raw[stamp], original)
        self.assertEqual(self.node.count_publishers('/chassis/odom'), 0)
        self.assertEqual(self.joint_pub.get_subscription_count(), 0)


if __name__ == '__main__':
    unittest.main()
