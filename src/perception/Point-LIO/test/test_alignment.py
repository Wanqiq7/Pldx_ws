"""Test measured-time alignment through the same output path used by LIO."""
import math
import unittest
from scipy.spatial.transform import Rotation as R
from test_kinematics import ChassisFixture


class AlignmentTest(ChassisFixture):
    def test_waits_for_bracketing_joint_sample_and_unwraps_pi(self):
        self.start()
        t0, midpoint, t1 = 100_000_000_000, 100_050_000_000, 100_100_000_000
        self.joint(t0, math.pi-.1, 2.)
        original = self.imu(midpoint, rotation=R.from_euler('z', math.pi), angular=(0., 0., 2.))
        self.wait(lambda: midpoint in self.raw)
        self.drain()
        self.assertNotIn(midpoint, self.outputs)
        self.assertEqual(self.raw[midpoint], original)
        self.joint(t1, -math.pi+.1, 2.)
        self.wait(lambda: midpoint in self.outputs)
        q = self.outputs[midpoint].pose.pose.orientation
        self.assertLess(R.from_quat([q.x, q.y, q.z, q.w]).magnitude(), 1e-12)
        self.assertAlmostEqual(self.outputs[midpoint].twist.twist.angular.z, 0., delta=1e-12)

    def test_reordered_feedback_and_clock_restart(self):
        self.start()
        self.joint(100_000_000_000, .1, 1.)
        self.joint(100_200_000_000, .3, 1.)
        self.joint(100_100_000_000, .2, 1.)
        self.imu(100_150_000_000, rotation=R.from_euler('z', .25), angular=(0., 0., 1.))
        self.wait(lambda: 100_150_000_000 in self.outputs)
        self.imu(100_300_000_000)
        self.wait(lambda: 100_300_000_000 in self.raw)
        self.imu(1_000_000_000, position=(4., 0., 0.))
        self.wait(lambda: 1_000_000_000 in self.raw)
        self.joint(1_000_000_000)
        self.wait(lambda: 1_000_000_000 in self.outputs)
        self.assertNotIn(100_300_000_000, self.outputs)
        self.assertEqual(self.outputs[1_000_000_000].pose.pose.position.x, 4.)

    def test_pending_history_is_bounded_without_blocking_raw_output(self):
        self.start()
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
