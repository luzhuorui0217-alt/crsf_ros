import math
import unittest
from pathlib import Path

import yaml

from crsf_ros.arbiter import ArbiterConfig, STOP_SIGNALS, VelocityArbiter, ZERO
from crsf_ros.manual import Mode


MANUAL = (0.4, 0, 0, 0, 0, -0.6)
NAV = (0.2, -0.1, 0, 0, 0, 0.7)


class ArbiterTests(unittest.TestCase):
    def setUp(self):
        self.a = VelocityArbiter(ArbiterConfig())

    def radio(self, now, mode=Mode.MANUAL, connected=True, enabled=True, held=True):
        for key, value in (("connected", connected), ("mode", mode),
                           ("manual_enabled", enabled), ("deadman", held)):
            self.a.signal(key, value, now)

    def drive(self, now=0.0):
        self.radio(now)
        self.a.command("manual", MANUAL, now)
        self.assertEqual(self.a.output(now).velocity, MANUAL)

    def stopped(self, now, reason=None):
        result = self.a.output(now)
        self.assertEqual(result.velocity, ZERO)
        if reason:
            self.assertEqual(result.reason, reason)

    def test_config(self):
        path = Path(__file__).resolve().parents[1] / "config" / "arbiter.yaml"
        self.assertEqual(ArbiterConfig(**yaml.safe_load(path.read_text(encoding="utf8"))),
                         ArbiterConfig())
        for params in (dict(publish_rate=0), dict(rc_timeout=math.inf),
                       dict(manual_timeout=0.01), dict(nav_timeout=-1), dict(nav_timeout=True)):
            with self.subTest(params=params), self.assertRaises(ValueError):
                ArbiterConfig(**params)

    def test_startup_stop_and_unknown_mode(self):
        self.a.command("nav", NAV, 0.0)
        self.stopped(0.0, "rc_disconnected")
        for mode, reason in ((0, "stop"), (9, "invalid_mode")):
            self.radio(0.0, mode)
            self.a.command("nav", NAV, 0.0)
            self.a.command("manual", MANUAL, 0.0)
            self.stopped(0.0, reason)

    def test_hold_and_center_permissions_are_independent(self):
        self.radio(0.0, enabled=False)
        self.a.command("manual", MANUAL, 0.0)
        self.stopped(0.0, "manual_disabled")
        self.radio(0.01, held=False)
        self.a.command("manual", MANUAL, 0.01)
        self.stopped(0.01, "deadman_released")
        self.a.signal("deadman", True, 0.02)
        self.stopped(0.02, "waiting_command")
        self.drive(0.03)
        self.a.signal("deadman", False, 0.04)
        self.stopped(0.04, "deadman_released")
        self.a.signal("deadman", True, 0.05)
        self.stopped(0.05, "waiting_command")

    def test_handover_never_replays_inactive_input(self):
        self.drive()
        self.a.command("nav", NAV, 0.01)
        self.assertEqual(self.a.output(0.01).velocity, MANUAL)
        self.radio(0.02, Mode.AUTO, enabled=False, held=False)
        self.stopped(0.02, "waiting_command")
        self.a.command("nav", NAV, 0.03)
        self.a.command("manual", ZERO, 0.03)
        self.assertEqual(self.a.output(0.04).velocity, NAV)
        self.radio(0.05)
        self.a.command("manual", MANUAL, 0.05)
        self.stopped(0.05, "switching")
        self.assertEqual(self.a.output(0.07).velocity, MANUAL)

    def test_velocity_timeouts_have_no_fallback(self):
        self.drive()
        self.a.command("nav", NAV, 0.14)
        self.stopped(0.15, "manual_timeout")
        self.radio(0.16, Mode.AUTO)
        self.stopped(0.16)
        self.a.command("nav", NAV, 0.17)
        for now in (0.30, 0.45, 0.60):
            self.radio(now, Mode.AUTO)
            self.a.command("manual", MANUAL, now)
            self.assertEqual(self.a.output(now).velocity, NAV)
        self.stopped(0.68, "nav_timeout")

    def test_each_rc_permission_expires_independently(self):
        signals = {"connected": True, "mode": 1, "manual_enabled": True, "deadman": True}
        for key, reason in (("connected", "rc_disconnected"), ("mode", "mode_timeout"),
                            ("manual_enabled", "manual_disabled"), ("deadman", "deadman_released")):
            with self.subTest(key=key):
                self.a = VelocityArbiter(ArbiterConfig())
                self.drive()
                for other, value in signals.items():
                    if other != key:
                        self.a.signal(other, value, 0.12)
                self.a.command("manual", MANUAL, 0.19)
                self.stopped(0.20, reason)
                self.a.signal(key, signals[key], 0.21)
                self.stopped(0.21, "waiting_command")

    def test_live_navigation_cannot_override_link_loss(self):
        self.radio(0, Mode.AUTO)
        self.a.command("nav", NAV, 0)
        self.assertEqual(self.a.output(0.01).velocity, NAV)
        self.a.signal("connected", False, 0.02)
        self.a.command("nav", NAV, 0.03)
        self.stopped(0.03, "rc_disconnected")
        self.radio(0.04, Mode.AUTO)
        self.stopped(0.04, "waiting_command")
        self.a.command("nav", NAV, 0.05)
        self.radio(0.30, Mode.AUTO)  # A gap without any intervening timer tick.
        self.stopped(0.30, "waiting_command")

    def test_every_interlock_latches_and_needs_centered_physical_stop(self):
        for key in STOP_SIGNALS:
            self.a = VelocityArbiter(ArbiterConfig())
            self.drive()
            self.a.signal(key, True, 0.01)
            self.stopped(0.01, key)
            self.a.signal(key, False, 0.02)
            self.a.command("manual", MANUAL, 0.02)
            self.stopped(0.02, "stop_latched")
            self.a.signal("stop_selected", True, 0.03)  # wrong mode
            self.radio(0.04, Mode.STOP, connected=False)
            self.a.signal("stop_selected", True, 0.04)
            self.radio(0.05, Mode.STOP)
            self.assertTrue(self.a.stop_latched)
            self.a.signal("stop_selected", True, 0.06)
            self.assertFalse(self.a.stop_latched)
            self.stopped(0.06, "stop")
            self.radio(0.07)
            self.stopped(0.07, "waiting_command")

    def test_simultaneous_stops_and_short_pulse(self):
        self.drive()
        self.a.signal("stop_request", True, 0.01)
        self.a.signal("emergency_stop", True, 0.01)
        self.stopped(0.01, "emergency_stop")
        self.a.signal("emergency_stop", False, 0.02)
        self.radio(0.02, Mode.STOP)
        self.a.signal("stop_selected", True, 0.02)
        self.stopped(0.02, "stop_request")
        self.a.signal("stop_request", False, 0.03)
        self.stopped(0.03, "stop_latched")
        self.a.signal("stop_selected", True, 0.04)
        self.drive(0.05)
        self.a.signal("chassis_fault", True, 0.06)
        self.a.signal("chassis_fault", False, 0.061)
        self.stopped(0.07, "stop_latched")

    def test_invalid_velocity_discards_previous_command(self):
        for invalid in (MANUAL[:5], (math.inf,) + MANUAL[1:], NAV[:5] + (math.nan,)):
            self.drive()
            self.a.command("manual", invalid, 0.01)
            self.stopped(0.01, "invalid_command")
