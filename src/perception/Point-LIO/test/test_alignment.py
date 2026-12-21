"""Test measured-time alignment through the same output path used by LIO."""
import math
import unittest

import numpy as np
from scipy.spatial.transform import Rotation as R
from test_kinematics import ChassisFixture
import rclpy
from sensor_msgs.msg import JointState
from tf2_msgs.msg import TFMessage


class AlignmentTest(ChassisFixture):
    def test_vision_chain_follows_independent_encoders_and_sim_joint_array(self):
        pub = self.node.create_publisher(JointState, '/sentry/gimbal/joint_states', 20)
        seen = {}
        self.node.create_subscription(
            TFMessage, '/tf', lambda msg: seen.update(
                {tf.child_frame_id: tf for tf in msg.transforms}), 100)
        self.start({'publish_tf': True})
        t = 100_000_000_000
        self.joint(t)
        self.imu(t)
        self.wait(lambda: t in self.outputs and 'base_link' in seen)
        self.assertNotIn('small_pitch', seen)
        self.wait(lambda: pub.get_subscription_count() == 1)

        def send(ns, names, angles):
            msg = JointState(name=names, position=angles)
            msg.header.frame_id = 'base_link'
            msg.header.stamp = rclpy.time.Time(nanoseconds=ns).to_msg()
            pub.publish(msg)

        children = ['yaw_link1', 'yaw_link4', 'small_pitch']
        send(t, ['yaw_joint1'], [.2])
        send(t+1_000_000, ['yaw_joint4'], [-.6])
        send(t+2_000_000, ['yaw_joint5'], [.2])
        self.drain()
        self.assertTrue(set(children).isdisjoint(seen))
        send(t+4_000_000, ['yaw_joint1'], [.4])
        send(t+5_000_000, ['yaw_joint4'], [-.2])
        self.wait(lambda: 'small_pitch' in seen)
        t += 2_000_000
        for i, (child, axis, angle) in enumerate(zip(children, 'zyy', [.3, -.5, .2])):
            self.assertEqual(self.key(seen[child]), t)
            q = seen[child].transform.rotation
            actual = R.from_quat([q.x, q.y, q.z, q.w])
            self.assertLess((actual.inv() * R.from_euler(axis, angle)).magnitude(), 1e-9)
        send(t+5_000_000, ['yaw_joint5'], [float('nan')])
        send(t+6, ['yaw_joint4', 'yaw_joint4'], [.1, .2])
        send(t-1, ['yaw_joint1'], [.4])
        send(t+7, ['yaw_joint1'], [])
        self.drain()
        self.assertEqual([self.key(seen[c]) for c in children], [t, t, t])

        send(t+500_000_000, ['yaw_joint5'], [0.])
        self.drain()
        self.assertEqual([self.key(seen[c]) for c in children], [t, t, t])
        t += 500_000_000
        send(t+10, ['yaw_joint5', 'yaw_joint1', 'yaw_joint2', 'yaw_joint4'],
             [1.6, 0., -1.6, -1.6])
        self.wait(lambda: all(self.key(seen[c]) == t+10 for c in children))
        pos, rot = np.zeros(3), R.identity()
        for parent, child in zip(['lidar_yaw_mount', *children], children):
            self.assertEqual(seen[child].header.frame_id, parent)
            tr = seen[child].transform
            p, q = tr.translation, tr.rotation
            pos += rot.apply([p.x, p.y, p.z])
            rot = rot * R.from_quat([q.x, q.y, q.z, q.w])
        np.testing.assert_allclose(pos, [.05446278, -.042, .20695096], atol=1e-7)
        self.assertLess(rot.magnitude(), 1e-9)

    def test_disconnect_skips_gap_and_recovers_without_blocking(self):
        self.start()
        t = 100_000_000_000
        self.joint(t)
        self.imu(t + 100_000_000)
        self.wait(lambda: t + 100_000_000 in self.raw)
        self.joint(t + 500_000_000)
        self.imu(t + 500_000_000)
        self.wait(lambda: t + 500_000_000 in self.outputs)
        self.assertNotIn(t + 100_000_000, self.outputs)

    def test_waits_for_bracketing_joint_sample_and_unwraps_pi(self):
        self.start()
        t0, midpoint, t1 = 100_000_000_000, 100_005_000_000, 100_010_000_000
        self.joint(t0, math.pi-.01, 2.)
        original = self.imu(midpoint, rotation=R.from_euler('z', math.pi), angular=(0., 0., 2.))
        self.wait(lambda: midpoint in self.raw)
        self.drain()
        self.assertNotIn(midpoint, self.outputs)
        self.assertEqual(self.raw[midpoint], original)
        self.joint(t1, -math.pi+.01, 2.)
        self.wait(lambda: midpoint in self.outputs)
        q = self.outputs[midpoint].pose.pose.orientation
        self.assertLess(R.from_quat([q.x, q.y, q.z, q.w]).magnitude(), 1e-12)
        self.assertAlmostEqual(self.outputs[midpoint].twist.twist.angular.z, 0., delta=1e-12)

    def test_reordered_feedback_and_clock_restart(self):
        self.start()
        self.joint(100_000_000_000, .1, 1.)
        self.joint(100_020_000_000, .12, 1.)
        self.joint(100_010_000_000, .11, 1.)
        self.imu(100_015_000_000, rotation=R.from_euler('z', .115), angular=(0., 0., 1.))
        self.wait(lambda: 100_015_000_000 in self.outputs)
        self.imu(100_300_000_000)
        self.wait(lambda: 100_300_000_000 in self.raw)
        self.imu(1_000_000_000, position=(4., 0., 0.))
        self.wait(lambda: 1_000_000_000 in self.raw)
        self.joint(1_000_000_000)
        self.wait(lambda: 1_000_000_000 in self.outputs)
        self.assertNotIn(100_300_000_000, self.outputs)
        self.assertEqual(self.outputs[1_000_000_000].pose.pose.position.x, 4.)

    def test_pending_history_is_bounded_without_blocking_raw_output(self):
        self.start({'max_joint_gap_ms': 3000})
        t0 = 100_000_000_000
        for i in range(2005):
            stamp = t0+i*1_000_000
            self.imu(stamp, position=(float(i), 0., 0.))
            # Confirm admission before the next sample: the probe input uses
            # sensor QoS and may otherwise drop a burst before it reaches LIO.
            self.wait(lambda: stamp in self.raw)
        last = t0+2004*1_000_000
        self.wait(lambda: last in self.raw)
        self.assertFalse(self.outputs)
        self.joint(t0)
        self.joint(t0+3_000_000_000)
        self.wait(lambda: last in self.outputs)
        self.assertGreaterEqual(min(self.outputs), t0+5*1_000_000)
        self.assertLessEqual(len(self.outputs), 2000)


if __name__ == '__main__':
    unittest.main()
