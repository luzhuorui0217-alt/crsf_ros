import math
import unittest
from pathlib import Path

import yaml

from crsf_ros.control import Config, Controller, Output, apply_deadzone, normalize
from crsf_ros.protocol import Parser


def rc(steer=992, forward=992, switch=1811):
    values = (steer, forward, 992, 992, switch) + (992,) * 11
    return sum(ch << (11 * i) for i, ch in enumerate(values)).to_bytes(22, "little")


def stats(quality):
    return bytes([70, 60, quality, 1, 0, 2, 0, 70, 100, 0])


LOW = rc(switch=172)
HIGH = rc()
MOVE = rc(172, 1811)


class ControlTests(unittest.TestCase):
    def setUp(self):
        self.c = Controller(Config())

    def arm(self, now=0.0):
        self.c.accept(0x16, LOW, now)
        self.c.accept(0x16, HIGH, now)
        self.c.accept(0x16, MOVE, now)
        self.assertEqual(self.c.output(now), Output(True, True, 0.5, 1.0))

    def test_defaults_match_yaml(self):
        path = Path(__file__).resolve().parents[1] / "config" / "crsf.yaml"
        cfg = yaml.safe_load(path.read_text(encoding="utf-8"))
        self.assertEqual(Parser(cfg.pop("addresses")).addresses, Parser().addresses)
        self.assertEqual(Config(**cfg), Config())

    def test_invalid_settings(self):
        for field, value in (("linear_channel", 0), ("angular_channel", 17),
                             ("enable_channel", 1), ("enable_channel", False),
                             ("channel_mid", 172), ("channel_max", 2048),
                             ("max_linear", -1), ("max_angular", math.inf),
                             ("deadzone", math.nan), ("deadzone", 1),
                             ("rc_timeout", 0), ("publish_rate", 0),
                             ("invert_linear", "false"), ("port", "")):
            with self.subTest(field=field), self.assertRaises(ValueError):
                Config(**{field: value})

    def test_normalization_and_deadzone(self):
        cfg = Config(channel_min=100, channel_mid=1000, channel_max=1800)
        points = (0, 100, 550, 1000, 1400, 1800, 2047)
        self.assertEqual([normalize(x, cfg) for x in points], [-1, -1, -0.5, 0, 0.5, 1, 1])
        self.assertEqual(apply_deadzone(-0.05, 0.05), 0)
        self.assertAlmostEqual(apply_deadzone(-0.525, 0.05), -0.5)
        self.assertEqual(apply_deadzone(1.0, 0.05), 1.0)

    def test_startup_switch_and_center_interlock(self):
        self.assertEqual(self.c.output(0), Output())
        sample = self.c.accept(0x16, MOVE, 0)
        self.assertEqual(sample.normalized[:2], (-1, 1))
        self.assertEqual(self.c.output(0), Output(connected=True))
        for frame in (LOW, MOVE, HIGH):  # high while deflected cancels arming
            self.c.accept(0x16, frame, 0)
            self.assertFalse(self.c.output(0).enabled)
        self.arm()
        self.c.accept(0x16, rc(172, 1811, 992), 0.01)
        self.assertEqual(self.c.output(0.01), Output(connected=True))

    def test_gap_even_if_output_not_polled(self):
        self.arm()
        self.assertTrue(self.c.output(0.29).enabled)
        self.c.accept(0x16, MOVE, 0.30)
        self.assertEqual(self.c.output(0.30), Output(connected=True))
        self.arm(0.31)
        self.c.accept(0x14, stats(90), 0.5)
        self.c.accept(0x16, bytes(21), 0.55)
        self.c.accept(0x17, bytes(22), 0.56)
        self.assertEqual(self.c.output(0.62), Output())

    def test_link_loss_while_receiver_holds_last_value(self):
        self.arm()
        self.c.accept(0x14, stats(0), 0.1)
        self.assertEqual(self.c.output(0.1), Output())
        for payload in (LOW, HIGH, MOVE):
            self.c.accept(0x16, payload, 0.2)
            self.assertEqual(self.c.output(0.2), Output())
        self.c.accept(0x14, stats(90), 0.3)
        self.assertEqual(self.c.output(0.3), Output())  # still waiting for RC
        self.c.accept(0x16, MOVE, 0.31)
        self.assertEqual(self.c.output(0.31), Output(connected=True))
        self.arm(0.32)
        for i in range(4, 14):
            self.c.accept(0x16, MOVE, i / 10)
        self.assertEqual(self.c.output(1.3), Output())

    def test_strict_link_check_and_reconnect(self):
        self.c = Controller(Config(require_link_stats=True))
        self.c.accept(0x16, LOW, 0)
        self.assertEqual(self.c.output(0), Output())
        self.c.accept(0x14, stats(99), 0.01)
        self.arm(0.02)
        self.c.reset()
        self.c.accept(0x16, MOVE, 0.03)
        self.assertEqual(self.c.output(0.03), Output())

    def test_custom_axes_and_no_switch(self):
        self.c = Controller(Config(linear_channel=1, angular_channel=2,
                                   enable_channel=0, invert_linear=True,
                                   invert_angular=False, max_angular=2.5))
        self.c.accept(0x16, MOVE, 0)
        self.assertFalse(self.c.output(0).enabled)
        self.c.accept(0x16, HIGH, 0.1)
        self.c.accept(0x16, MOVE, 0.2)
        self.assertEqual(self.c.output(0.2), Output(True, True, 0.5, 2.5))
