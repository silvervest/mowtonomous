import unittest

from mower_rc.drive import HEARTBEAT_TIMEOUT_S, RELEASE_DELAY_S, Commander, Limits, Ramp, mix

LIM = Limits(max_speed=0.5, max_turn=1.5, track_m=0.45, accel=0.8, decel=2.0)


class TestMix(unittest.TestCase):
    def test_straight(self):
        self.assertEqual(mix(1.0, 0.0, LIM), (0.5, 0.5))
        self.assertEqual(mix(-1.0, 0.0, LIM), (-0.5, -0.5))

    def test_spin_in_place_left(self):
        left, right = mix(0.0, 1.0, LIM)
        self.assertAlmostEqual(left, -right)
        self.assertLess(left, 0)
        self.assertLessEqual(abs(right), LIM.max_speed)

    def test_never_exceeds_cap_and_keeps_ratio(self):
        left, right = mix(1.0, 1.0, LIM)
        self.assertAlmostEqual(max(abs(left), abs(right)), LIM.max_speed)
        raw_l = 0.5 - 1.5 * 0.45 / 2
        raw_r = 0.5 + 1.5 * 0.45 / 2
        self.assertAlmostEqual(left / right, raw_l / raw_r)

    def test_inputs_clamped(self):
        self.assertEqual(mix(5.0, 0.0, LIM), (0.5, 0.5))


class TestCommander(unittest.TestCase):
    def test_no_heartbeat_means_zero(self):
        c = Commander(LIM)
        self.assertEqual(c.target(0.0), (0.0, 0.0))

    def test_hold_drives(self):
        c = Commander(LIM)
        c.heartbeat(10.0, 1.0, 0.0, True)
        self.assertEqual(c.target(10.05), (0.5, 0.5))

    def test_not_holding_means_zero(self):
        c = Commander(LIM)
        c.heartbeat(10.0, 1.0, 0.0, False)
        self.assertEqual(c.target(10.05), (0.0, 0.0))

    def test_stale_heartbeat_means_zero(self):
        c = Commander(LIM)
        c.heartbeat(10.0, 1.0, 0.0, True)
        self.assertEqual(c.target(10.0 + HEARTBEAT_TIMEOUT_S + 0.01), (0.0, 0.0))
        self.assertFalse(c.link_ok(10.0 + HEARTBEAT_TIMEOUT_S + 0.01))

    def test_driving_flag(self):
        c = Commander(LIM)
        self.assertFalse(c.driving(0.0))
        c.heartbeat(10.0, 0.5, 0.0, True)
        self.assertTrue(c.driving(10.1))
        self.assertFalse(c.driving(10.0 + HEARTBEAT_TIMEOUT_S + 0.01))
        c.heartbeat(11.0, 0.5, 0.0, False)
        self.assertFalse(c.driving(11.01))

    def test_stop_clears(self):
        c = Commander(LIM)
        c.heartbeat(10.0, 1.0, 0.0, True)
        c.stop()
        self.assertEqual(c.target(10.01), (0.0, 0.0))

    def test_cap_scales(self):
        c = Commander(LIM)
        c.heartbeat(10.0, 1.0, 0.0, True, cap=0.5)
        self.assertEqual(c.target(10.01), (0.25, 0.25))

    def test_garbage_cap_clamped(self):
        c = Commander(LIM)
        c.heartbeat(10.0, 1.0, 0.0, True, cap=7)
        self.assertEqual(c.target(10.01), (0.5, 0.5))


class TestIdleMode(unittest.TestCase):
    def test_brake_by_default(self):
        c = Commander(LIM)
        c.heartbeat(10.0, 0, 0, False)
        self.assertEqual(c.idle_action(10.05), "brake")

    def test_free_when_connected_and_idle(self):
        c = Commander(LIM, "free")
        c.heartbeat(10.0, 0, 0, False)
        self.assertEqual(c.idle_action(10.05), "release")

    def test_hold_when_idle(self):
        c = Commander(LIM, "hold")
        c.heartbeat(10.0, 0, 0, False)
        self.assertEqual(c.idle_action(10.05), "hold")

    def test_idle_modes_wait_after_driving(self):
        for mode, want in (("free", "release"), ("hold", "hold")):
            c = Commander(LIM, mode)
            c.heartbeat(10.0, 1.0, 0, True)
            c.target(10.0)                              # drove at t=10.0
            c.heartbeat(10.1, 0, 0, False)              # released the joystick
            self.assertEqual(c.idle_action(10.2), "brake")      # still stopping
            c.heartbeat(10.0 + RELEASE_DELAY_S, 0, 0, False)
            self.assertEqual(c.idle_action(10.0 + RELEASE_DELAY_S + 0.01), want)

    def test_never_idle_mode_while_holding_joystick(self):
        for mode in ("free", "hold"):
            c = Commander(LIM, mode)
            c.heartbeat(10.0, 0, 0, True)
            self.assertEqual(c.idle_action(10.05), "brake")

    def test_link_loss_free_brakes_hold_keeps_holding(self):
        late = 10.0 + HEARTBEAT_TIMEOUT_S + 0.01
        c = Commander(LIM, "free")
        c.heartbeat(10.0, 0, 0, False)
        self.assertEqual(c.idle_action(late), "brake")
        c = Commander(LIM, "hold")
        c.heartbeat(10.0, 0, 0, False)
        self.assertEqual(c.idle_action(late), "hold")

    def test_bad_mode_ignored(self):
        c = Commander(LIM, "nonsense")
        self.assertEqual(c.idle_mode, "brake")
        c.set_idle_mode("free")
        c.set_idle_mode("bogus")
        self.assertEqual(c.idle_mode, "free")


class TestRamp(unittest.TestCase):
    def test_accel_limited(self):
        r = Ramp(LIM)
        self.assertAlmostEqual(r.step(0.5, 0.1), 0.08)     # 0.8 m/s^2 * 0.1 s

    def test_decel_faster_than_accel(self):
        r = Ramp(LIM)
        r.value = 0.5
        self.assertAlmostEqual(r.step(0.0, 0.1), 0.3)      # 2.0 m/s^2 * 0.1 s

    def test_reaches_target(self):
        r = Ramp(LIM)
        for _ in range(100):
            r.step(0.3, 0.02)
        self.assertAlmostEqual(r.value, 0.3)


if __name__ == "__main__":
    unittest.main()
