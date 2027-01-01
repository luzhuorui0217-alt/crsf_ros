"""Deterministic output tests: monotonic time is injected, no ROS clock needed."""

import math
import random
import unittest

from crsf_ros.arbiter import ArbiterConfig, Decision, STOP_SIGNALS, VelocityArbiter, ZERO
from crsf_ros.manual import Mode
from crsf_ros.smoothing import VelocitySmoother


def twist(x, yaw):
    return (x, 0.0, 0.0, 0.0, 0.0, yaw)


class SmoothingTests(unittest.TestCase):
    def setUp(self):
        self.cfg = ArbiterConfig()
        self.s = VelocitySmoother(self.cfg)

    def sample(self, tick, x, yaw, source="manual"):
        return self.s.step(Decision(source, twist(x, yaw)), tick / 50.0).velocity

    def test_rate_parameters_must_be_finite_and_positive(self):
        for name in ("linear_accel", "linear_decel", "angular_accel", "angular_decel"):
            for value in (0.0, -1, math.nan, math.inf, True):
                with self.subTest(name=name, value=value), self.assertRaises(ValueError):
                    ArbiterConfig(**{name: value})

    def test_forward_and_reverse_acceleration_then_stick_neutral(self):
        for sign in (1, -1):
            self.s = VelocitySmoother(self.cfg)
            for i in range(56):
                result = self.sample(i, sign * 0.5, sign)
                self.assertAlmostEqual(result[0], sign * min(0.5, 0.01 * i))
                self.assertAlmostEqual(result[5], sign * min(1, 0.02 * i))
            for i in range(1, 28):
                result = self.sample(55 + i, 0, 0)
                self.assertAlmostEqual(result[0], sign * max(0, 0.5 - 0.02 * i))
                self.assertAlmostEqual(result[5], sign * max(0, 1 - 0.04 * i))
            self.assertEqual(result, ZERO)

    def test_non_round_targets_reverse_via_exact_zero(self):
        for source in ("manual", "nav"):
            self.s = VelocitySmoother(self.cfg)
            for tick in range(4):
                self.sample(tick, 0.025, -0.05, source)
            self.assertEqual(self.sample(3, 0.025, -0.05, source), twist(0.025, -0.05))
            before = self.sample(4, -0.25, 0.5, source)
            self.assertAlmostEqual(before[0], 0.005)
            self.assertAlmostEqual(before[5], -0.01)
            self.assertEqual(self.sample(5, -0.25, 0.5, source), ZERO)
            after = self.sample(6, -0.25, 0.5, source)
            self.assertAlmostEqual(after[0], -0.01)
            self.assertAlmostEqual(after[5], 0.02)

    def test_limits_are_independent_and_navigation_zero_is_immediate(self):
        self.s = VelocitySmoother(ArbiterConfig(
            linear_accel=1.0, linear_decel=0.5, angular_accel=2.5, angular_decel=1.5))
        for i in range(11):
            self.sample(i, 0.5, -1, "nav")
        result = self.sample(11, 0.1, -0.2, "nav")
        self.assertAlmostEqual(result[0], 0.19)
        self.assertAlmostEqual(result[5], -0.47)
        self.assertEqual(self.sample(12, 0, 0, "nav"), ZERO)
        self.assertAlmostEqual(self.sample(13, 0.5, 1, "nav")[0], 0.02)

    def test_changing_lateral_target_cannot_block_reversal(self):
        forward = Decision("nav", (0.5, 0.2, 0, 0, 0, 0))
        for i in range(61):
            last = self.s.step(forward, i / 50).velocity
        self.assertEqual(last, forward.velocity)
        speeds = []
        for i in range(61, 111):
            lateral = (1.0, 1.0, 0.05)[i % 3]
            target = Decision("nav", (-0.5, lateral, 0, 0, 0, 0))
            speeds.append(self.s.step(target, i / 50).velocity[0])
        self.assertIn(0.0, speeds)
        self.assertLess(speeds[-1], 0.0)

    def test_navigation_zero_and_timeout_between_output_ticks(self):
        arbiter = VelocityArbiter(self.cfg)
        target = twist(0.5, -1)
        for i in range(36):
            now = i / 50
            arbiter.signal("connected", True, now)
            arbiter.signal("mode", Mode.AUTO, now)
            if i < 10:
                arbiter.command("nav", target, now)
            if i == 9:
                arbiter.command("nav", ZERO, now)
                arbiter.command("nav", target, now)
            if i == 34:
                arbiter.command("nav", target, now)
            result = self.s.step(arbiter.output(now), now)
            if i in (8, 33):
                self.assertGreater(result.velocity[0], 0)
            if i in (9, 34):
                self.assertEqual(result, Decision("nav" if i == 9 else "nav_timeout"))
            if i in (10, 35):
                self.assertAlmostEqual(result.velocity[0], 0.01)

    def test_diagonal_motion_and_no_overshoot_with_jitter(self):
        rng = random.Random(120)
        now, last = 0.0, ZERO
        self.s.step(Decision("stop"), now)
        for i in range(500):
            if i % 17 == 0:
                target = tuple(rng.uniform(-0.5, 0.5) for _ in range(6))
            dt = rng.uniform(0.005, 0.035)
            now += dt
            new = self.s.step(Decision("nav", target), now).velocity
            for a, b, goal in zip(last, new, target):
                self.assertLessEqual(min(a, goal), b)
                self.assertGreaterEqual(max(a, goal), b)
                self.assertGreaterEqual(a * b, 0.0)
            for start, accel, decel in ((0, 0.5, 1.0), (3, 1.0, 2.0)):
                budget = [(new[j] - last[j]) / (accel if abs(new[j]) > abs(last[j]) else decel)
                          for j in range(start, start + 3)]
                self.assertLessEqual(math.hypot(*budget), dt + 1e-12)
            last = new

    def test_elapsed_time_jitter_stall_and_clock_reset(self):
        target = Decision("manual", twist(0.5, 1))
        self.assertEqual(self.s.step(target, 5.0).velocity, ZERO)
        self.assertAlmostEqual(self.s.step(target, 5.01).velocity[0], 0.005)
        self.assertAlmostEqual(self.s.step(target, 5.01).velocity[0], 0.005)
        self.assertAlmostEqual(self.s.step(target, 5.14).velocity[0], 0.025)
        self.assertEqual(self.s.step(target, 6.0), Decision("output_gap"))
        self.assertAlmostEqual(self.s.step(target, 6.02).velocity[0], 0.01)
        self.assertEqual(self.s.step(target, 3.0), Decision("output_gap"))

    def test_hard_stop_clears_ramp_even_if_a_new_source_is_ready(self):
        for reason in (*STOP_SIGNALS, "manual_disabled", "deadman_released",
                       "rc_disconnected", "mode_timeout", "stop", "switching",
                       "waiting_command", "invalid_command", "stop_latched",
                       "manual_timeout", "nav_timeout", "shutdown"):
            with self.subTest(reason=reason):
                self.s = VelocitySmoother(self.cfg)
                for i in range(21):
                    self.sample(i, 0.5, 1)
                self.assertEqual(self.s.step(Decision(reason), 0.42), Decision(reason))
                result = self.sample(22, -0.5, -1, "nav")
                self.assertAlmostEqual(result[0], -0.01)
                self.assertAlmostEqual(result[5], -0.02)

    def test_actual_arbiter_handover_timeout_and_estop(self):
        arbiter = VelocityArbiter(self.cfg)

        def cycle(now, mode, source=None):
            arbiter.signal("connected", True, now)
            arbiter.signal("mode", mode, now)
            arbiter.signal("manual_enabled", mode == Mode.MANUAL, now)
            arbiter.signal("deadman", True, now)
            if source:
                arbiter.command(source, twist(0.5, 1), now)
            return self.s.step(arbiter.output(now), now)

        for i in range(8):
            result = cycle(i / 50, Mode.MANUAL, "manual")
        self.assertAlmostEqual(result.velocity[0], 0.07)
        self.assertEqual(cycle(0.16, Mode.AUTO, "nav"), Decision("switching"))
        self.assertAlmostEqual(cycle(0.18, Mode.AUTO, "nav").velocity[0], 0.01)
        for i in range(10, 34):
            cycle(i / 50, Mode.AUTO)
        self.assertEqual(cycle(0.70, Mode.AUTO), Decision("nav_timeout"))
        for i in range(36, 46):
            cycle(i / 50, Mode.AUTO, "nav")
        arbiter.signal("emergency_stop", True, 0.91)
        self.assertEqual(cycle(0.92, Mode.AUTO, "nav"), Decision("emergency_stop"))
