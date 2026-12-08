import unittest
from types import SimpleNamespace
from franka_quest.gripper import TriggerGripper, GripperGate


class GripperTests(unittest.TestCase):
    def sample(self, seq, t, trigger, valid=True):
        return SimpleNamespace(sequence=seq, sent=t, valid=valid, trigger=trigger, grip=0)

    def test_trigger_closes_and_release_opens_without_grip(self):
        g = TriggerGripper()
        for i in range(51):
            g.update(self.sample(i, 1+i*.01, 1), 1+i*.01)
        self.assertAlmostEqual(g.width, 0)
        for i in range(51, 102):
            g.update(self.sample(i, 1+i*.01, 0), 1+i*.01)
        self.assertAlmostEqual(g.width, .08)

    def test_tracking_loss_and_timeout_freeze_width(self):
        g = TriggerGripper()
        g.update(self.sample(0, 1, 1), 1)
        g.update(self.sample(1, 1.1, 1), 1.1)
        before = g.width
        self.assertEqual(g.update(self.sample(2, 1.11, 0, False), 1.11), before)
        self.assertEqual(g.update(None, 1.4), before)

    def test_out_of_order_and_malformed_do_not_move(self):
        g = TriggerGripper()
        g.update(self.sample(2, 1, 1), 1)
        self.assertEqual(g.update(self.sample(1, 1.01, 1), 1.01), .08)
        self.assertEqual(g.update(self.sample(3, 1.02, 1), 1.02, malformed=True), .08)

    def test_hysteresis(self):
        g = TriggerGripper()
        g.update(self.sample(0, 1, .6), 1)
        g.update(self.sample(1, 1.01, .5), 1.01)
        self.assertEqual(g.target, 0)
        g.update(self.sample(2, 1.02, .4), 1.02)
        self.assertEqual(g.target, .08)


class ResponsiveTriggerTests(unittest.TestCase):
    def test_light_pull_and_full_release_with_hysteresis(self):
        g = TriggerGripper(close_threshold=.15, open_threshold=.05)
        for seq, (value, expected) in enumerate(((0, .08), (.16, 0), (.1, 0), (.04, .08))):
            t = 1 + seq * .01
            sample = SimpleNamespace(sequence=seq, sent=t, valid=True, trigger=value)
            g.update(sample, t)
            self.assertEqual(g.target, expected)

    def test_invalid_thresholds_rejected(self):
        for close, opened in ((.1, .2), (0, 0), (1.1, .05), (float('nan'), .05)):
            with self.assertRaises(ValueError):
                TriggerGripper(close_threshold=close, open_threshold=opened)


class GateTests(unittest.TestCase):
    def test_no_motion_on_start_or_first_release(self):
        g = GripperGate()
        g.receive(0, 1)
        self.assertIsNone(g.target(1, True))
        g.receive(.08, 1.01)
        self.assertIsNone(g.target(1.01, True))
        g.receive(0, 1.02)
        self.assertEqual(g.target(1.02, True), 0)
        g.receive(.08, 1.03)
        self.assertEqual(g.target(1.03, True), .08)

    def test_timeout_requires_release_even_without_timer_tick(self):
        g = GripperGate()
        g.receive(.08, 1)
        g.receive(0, 1.01)
        g.receive(0, 1.5)
        self.assertIsNone(g.target(1.5, True))
        g.receive(.08, 1.51)
        self.assertIsNone(g.target(1.51, True))

    def test_feedback_loss_and_bad_width_disarm(self):
        g = GripperGate()
        g.receive(.08, 1)
        g.receive(0, 1.01)
        self.assertIsNone(g.target(1.02, False))
        g.receive(.08, 1.03)
        g.receive(float("nan"), 1.04)
        self.assertIsNone(g.target(1.04, True))
