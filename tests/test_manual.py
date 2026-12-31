import math
import unittest
from pathlib import Path

import yaml

from crsf_ros.manual import Command, ManualConfig, ManualController, Mode


def axes(x=0.0, z=0.0, mode=0.0, gear=-1.0):
    result = [0.0] * 16
    result[2], result[0], result[9], result[8] = x, z, mode, gear
    return result


class ManualTests(unittest.TestCase):
    def setUp(self):
        self.ctl = ManualController(ManualConfig())

    def send(self, now=0.0, **sticks):
        self.ctl.update(axes(**sticks), True, now)
        return self.ctl.output(now)

    def arm(self):
        self.assertEqual(self.send(mode=-1), Command())
        self.assertTrue(self.send().enabled)

    def test_yaml_and_validation(self):
        path = Path(__file__).resolve().parents[1] / "config" / "manual.yaml"
        self.assertEqual(ManualConfig(**yaml.safe_load(path.read_text(encoding="utf8"))),
                         ManualConfig())
        for params in (dict(speed_channel=10), dict(linear_channel=0),
                       dict(steering_channel=17), dict(invert_mode="false"),
                       dict(deadzone=1), dict(high_linear=math.inf),
                       dict(low_angular=-1), dict(low_linear=0.75),
                       dict(high_angular=0.1), dict(input_timeout=0.01),
                       dict(publish_rate=0)):
            with self.subTest(params=params), self.assertRaises(ValueError):
                ManualConfig(**params)

    def test_startup_requires_stop_and_center(self):
        self.assertEqual(self.send(mode=1), Command())
        self.assertEqual(self.send(x=1), Command())
        self.send(mode=-1, z=0.5)
        self.assertEqual(self.send(), Command())
        self.send(mode=-1)
        self.assertEqual(self.send(x=1), Command(mode=Mode.MANUAL))
        self.assertTrue(self.send().enabled)

    def test_sticks_speed_and_signs(self):
        self.arm()
        self.assertEqual(self.send(x=1, z=-1), Command(Mode.MANUAL, False, True, 0.25, 0.5))
        self.assertEqual(self.send(x=-1, z=1, gear=1), Command(Mode.MANUAL, True, True, -0.5, -1))
        self.assertEqual(self.send(gear=0.5, x=1).linear, 0.25)
        self.assertEqual(self.send(gear=0.51, x=1).linear, 0.5)
        self.assertAlmostEqual(self.send(x=0.525).linear, 0.125)
        self.assertEqual(self.send(x=-0.05, z=0.04), Command(Mode.MANUAL, False, True))

    def test_stop_auto_and_manual_reentry(self):
        self.arm()
        self.send(x=1)
        self.assertEqual(self.send(mode=1, x=1, z=-1), Command(Mode.AUTO))
        self.assertEqual(self.send(z=-1), Command(Mode.MANUAL))
        self.assertTrue(self.send().enabled)
        self.assertEqual(self.send(mode=-1, x=-1), Command())
        self.assertEqual(self.send(mode=0, x=-1), Command())

    def test_ambiguous_switch_stops(self):
        self.arm()
        for position in (-0.4, 0.4):
            self.assertEqual(self.send(mode=position, x=1), Command())
            self.assertEqual(self.send(x=1), Command(Mode.MANUAL))
            self.assertTrue(self.send().enabled)

    def test_invalid_input_clears_interlock(self):
        for bad in ([], [0.0] * 15, [0.0] * 17, axes(x=math.nan), axes(z=math.inf),
                    axes(gear=-1.1), axes(mode=1.1)):
            self.arm()
            self.send(x=1)
            self.ctl.update(bad, True, 0.01)
            self.assertEqual(self.ctl.output(0.01), Command())
            self.assertEqual(self.send(0.02, x=1), Command())
        self.arm()
        self.ctl.update(axes(x=1), False, 0.01)
        self.assertEqual(self.ctl.output(0.01), Command())

    def test_timeout_even_without_intermediate_ticks(self):
        self.arm()
        self.send(x=1)
        self.assertTrue(self.ctl.output(0.149).enabled)
        self.assertEqual(self.ctl.output(0.15), Command())
        self.arm()
        self.send(mode=1)
        self.assertEqual(self.send(0.2, mode=1), Command())

    def test_queued_input_does_not_get_a_fresh_timeout(self):
        self.arm()
        self.ctl.update(axes(x=1), True, 0.12, age=0.10)
        self.assertTrue(self.ctl.output(0.16).enabled)
        self.assertEqual(self.ctl.output(0.18), Command())
        for age in (-1, 0.15, 1.0, math.nan):
            self.arm()
            self.ctl.update(axes(x=1), True, 0.01, age=age)
            self.assertEqual(self.ctl.output(0.01), Command())

    def test_custom_mapping_and_inversions(self):
        self.ctl = ManualController(ManualConfig(
            linear_channel=5, steering_channel=6, mode_channel=7, speed_channel=8,
            deadman_channel=11,
            invert_linear=True, invert_steering=False, invert_mode=True, invert_speed=True))
        values = [0.0] * 16
        values[6] = 1
        self.ctl.update(values, True, 0)
        values[6] = 0
        self.ctl.update(values, True, 0.01)
        values[4:8] = [1, -1, 0, -1]
        self.ctl.update(values, True, 0.02)
        self.assertEqual(self.ctl.output(0.02), Command(Mode.MANUAL, True, True, -0.5, -1))

    def test_physical_stop_and_hold_to_run(self):
        with self.assertRaises(ValueError):
            ManualConfig(deadman_channel=3)
        self.send(mode=1)  # locked STOP is not a physical reset
        self.assertFalse(self.ctl.stop_selected)
        self.send(mode=-1, x=1)
        self.assertFalse(self.ctl.stop_selected)
        self.send(mode=-1)
        self.assertTrue(self.ctl.stop_selected)
        data = axes()
        for value in (-1, 0.5, 1, 0, 1):
            data[5] = value
            self.ctl.update(data, True, 0.01)
            self.assertEqual(self.ctl.deadman, value > 0.5)
            self.assertFalse(self.ctl.stop_selected)
        self.ctl.output(0.2)
        self.assertFalse(self.ctl.deadman)
        self.assertFalse(self.ctl.stop_selected)
