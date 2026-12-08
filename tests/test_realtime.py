import unittest

from franka_quest.realtime import plan


class RealtimePlanTests(unittest.TestCase):
    def test_off_ignores_rt_even_on_rt_kernel(self):
        p = plan("off", rt_kernel=True, rtprio=99, governors=["performance"])
        self.assertEqual(p.env["FRANKA_REALTIME_CONFIG"], "ignore")
        self.assertEqual(p.libfranka_config, "ignore")
        self.assertFalse(p.errors)

    def test_off_on_generic_kernel_without_rtprio_only_warns(self):
        p = plan("off", rt_kernel=False, rtprio=0, governors=["powersave"])
        self.assertFalse(p.errors)
        self.assertEqual(len(p.warnings), 3)

    def test_auto_on_rt_kernel_enforces_and_needs_rtprio(self):
        self.assertEqual(plan("auto", True, 99).libfranka_config, "enforce")
        self.assertTrue(plan("auto", True, 0).errors)

    def test_auto_on_generic_kernel_is_ignore(self):
        p = plan("auto", rt_kernel=False, rtprio=99)
        self.assertEqual(p.libfranka_config, "ignore")
        self.assertFalse(p.errors)

    def test_rejects_unknown_mode(self):
        with self.assertRaises(ValueError):
            plan("on", True, 99)


if __name__ == "__main__":
    unittest.main()
