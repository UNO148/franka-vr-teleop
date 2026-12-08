import json
from pathlib import Path
import unittest
import numpy as np
from franka_quest.packets import Sample
from franka_quest.legacy.tracking import ServoLogic


class ServoTests(unittest.TestCase):
    def setUp(self):
        self.logic = ServoLogic(json.loads((Path(__file__).resolve().parents[1] / "config/preview.json").read_text()))
        self.p = [0.4, 0., 0.4]
        self.q = [1., 0., 0., 0.]

    def feed(self, sequence, now, grip, z=0):
        s = Sample.parse(dict(version=1, sequence=sequence, sent=now, valid=True,
                              position=[0, 0, z], quaternion_xyzw=[0, 0, 0, 1], grip=grip, trigger=0))
        return self.logic.update(s, now, self.p, self.q)

    def test_anchor_is_measured_pose(self):
        self.feed(0, 1, 0)
        v = self.feed(1, 1.01, 1)
        np.testing.assert_allclose(v, 0)
        np.testing.assert_allclose(self.logic.mapper.p, self.p)
        self.assertGreater(self.feed(2, 1.02, 1, -0.01)[0], 0)

    def test_release_zero_and_no_catchup(self):
        self.feed(0, 1, 0)
        self.feed(1, 1.01, 1)
        self.feed(2, 1.02, 1, -0.01)
        np.testing.assert_allclose(self.feed(3, 1.03, 0), 0)
        np.testing.assert_allclose(self.feed(4, 1.04, 1, -0.5), 0)

    def test_input_timeout_and_feedback_loss(self):
        self.feed(0, 1, 0)
        self.feed(1, 1.01, 1)
        np.testing.assert_allclose(self.logic.update(None, 1.3, self.p, self.q), 0)
        np.testing.assert_allclose(self.feed(2, 1.31, 1), 0)
        self.feed(3, 1.32, 0)
        self.feed(4, 1.33, 1)
        np.testing.assert_allclose(self.logic.update(None, 1.34, self.p, self.q, False), 0)
        self.assertEqual(self.logic.mapper.status, "feedback_missing")

    def test_fake_large_target_and_lag_remain_bounded(self):
        config = json.loads((Path(__file__).resolve().parents[1] / "config/vr_fake.json").read_text())
        self.logic = ServoLogic(config)
        self.feed(0, 1, 0)
        self.feed(1, 1.01, 1)
        # Stationary feedback models a downstream slowdown. A far-away target
        # must not accumulate or force a re-clutch in fake mode.
        for i in range(2, 202):
            v = self.feed(i, 1 + i * .01, 1, -1.)
            self.assertEqual(self.logic.mapper.status, "engaged")
            self.assertLessEqual(np.linalg.norm(v[:3]), 0.200001)
            self.assertLessEqual(np.linalg.norm(self.logic.mapper.p - self.p), 0.030001)
            self.assertTrue(np.all(self.logic.mapper.p <= self.logic.mapper.high))
        np.testing.assert_allclose(self.feed(202, 3.02, 0), 0)
        np.testing.assert_allclose(self.logic.update(None, 3.3, self.p, self.q), 0)

    def test_real_tracking_error_still_latches(self):
        self.feed(0, 1, 0)
        self.feed(1, 1.01, 1)
        self.logic.mapper.p = np.array(self.p) + [0.06, 0, 0]
        np.testing.assert_allclose(self.logic.update(None, 1.02, self.p, self.q), 0)
        self.assertEqual(self.logic.mapper.status, "tracking_error")


if __name__ == "__main__":
    unittest.main()


class ServoStartGuardTests(unittest.TestCase):
    def test_default_urdf_pose_is_not_consistent_with_hardware(self):
        from franka_quest.legacy.tracking import arm_positions, states_consistent
        names = [f"fr3_joint{i}" for i in range(1, 8)]
        hardware = arm_positions(names, [0.03, 0.07, 0.01, -1.60, -0.05, 1.50, 0.09])
        default = arm_positions(names, [0, 0, 0, -1.597, 0, 2.5307, 0])
        self.assertFalse(states_consistent(default, hardware))
        shuffled = arm_positions(list(reversed(names)) + ["fr3_finger_joint1"],
                                 [0.09, 1.50, -0.05, -1.60, 0.01, 0.07, 0.03, 0.04])
        self.assertTrue(states_consistent(shuffled, hardware))

    def test_incomplete_states_are_rejected(self):
        from franka_quest.legacy.tracking import arm_positions, states_consistent
        self.assertIsNone(arm_positions(["fr3_joint1"], [0.0]))
        self.assertIsNone(arm_positions([f"fr3_joint{i}" for i in range(1, 8)], []))
        self.assertFalse(states_consistent(None, None))

class StagedTrackingTests(unittest.TestCase):
    def test_each_stage_latches_above_its_tracking_limit(self):
        root = Path(__file__).resolve().parents[1]
        for stage in (1, 2, 3):
            config = json.loads((root / f'config/vr_real_stage{stage}.json').read_text())
            logic = ServoLogic(config)
            p, q = [0.4, 0., 0.4], [1., 0., 0., 0.]
            for seq, grip in ((0, 0), (1, 1)):
                sample = Sample.parse(dict(version=1, sequence=seq, sent=1 + seq * .01,
                    valid=True, position=[0, 0, 0], quaternion_xyzw=[0, 0, 0, 1],
                    grip=grip, trigger=0))
                logic.update(sample, sample.sent, p, q)
            limit = config['max_tracking_position_error']
            logic.mapper.p = np.array(p) + [limit * .99, 0, 0]
            self.assertGreater(logic.update(None, 1.02, p, q)[0], 0)
            logic.mapper.p = np.array(p) + [limit * 1.01, 0, 0]
            np.testing.assert_allclose(logic.update(None, 1.03, p, q), 0)
            self.assertEqual(logic.mapper.status, 'tracking_error')

    def test_invalid_tracking_limits_rejected(self):
        config = json.loads((Path(__file__).resolve().parents[1] / 'config/vr_real.json').read_text())
        for value in (0, -1, float('nan'), .101):
            with self.assertRaises(ValueError):
                ServoLogic(dict(config, max_tracking_position_error=value))

class ResponsiveProfileTests(unittest.TestCase):
    def test_one_to_one_target_is_rate_limited_and_release_stops(self):
        config = json.loads((Path(__file__).resolve().parents[1] / 'config/vr_real_responsive.json').read_text())
        logic = ServoLogic(config)
        p, q = np.array([.4, 0., .4]), [1., 0., 0., 0.]
        initial = p.copy()
        previous_target = p.copy()
        for seq in range(102):
            t = 1 + seq * .01
            sample = Sample.parse(dict(version=1, sequence=seq, sent=t, valid=True,
                position=[0, 0, -.05 if seq >= 2 else 0],
                quaternion_xyzw=[0, 0, 0, 1], grip=0 if seq == 0 else 1, trigger=0))
            twist = logic.update(sample, t, p, q)
            self.assertLessEqual(np.linalg.norm(twist[:3]), .180001)
            self.assertLessEqual(np.linalg.norm(logic.mapper.p - previous_target), .00180001)
            previous_target = logic.mapper.p.copy()
            p += twist[:3] * .01
        np.testing.assert_allclose(logic.mapper.p - initial, [.05, 0, 0], atol=1e-9)
        self.assertLess(np.linalg.norm(p - logic.mapper.p), 1e-5)
        release = Sample.parse(dict(version=1, sequence=102, sent=2.02, valid=True,
            position=[0, 0, -.05], quaternion_xyzw=[0, 0, 0, 1], grip=0, trigger=0))
        np.testing.assert_allclose(logic.update(release, 2.02, p, q), 0)
        np.testing.assert_allclose(logic.update(None, 2.4, p, q), 0)
