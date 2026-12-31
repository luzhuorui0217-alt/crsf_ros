"""D4WD SBUS regression tests with no hardware or ROS dependencies."""

import unittest
from pathlib import Path
from unittest.mock import Mock

import yaml

from crsf_ros.control import Output
from crsf_ros.receiver import Receiver
from crsf_ros.sbus import SbusConfig, SbusController, SbusParser, map_channel


def pack(values):
    data = bytearray(22)
    for i, value in enumerate(values):
        for bit in range(11):
            index = 11 * i + bit
            data[index // 8] |= ((value >> bit) & 1) << (index % 8)
    return bytes(data)


def frame(mode=1659, x=992, y=992, z=992, flags=0):
    values = [992] * 16
    values[0], values[1], values[3], values[9] = y, x, z, mode
    return b"\x0f" + pack(values) + bytes((flags, 0))


NEUTRAL = frame(mode=992)
HIGH = frame()
MOVE = frame(x=1659, y=326, z=1659)
DRIVE = NEUTRAL + HIGH + MOVE
MOVING = Output(connected=True, enabled=True, linear=0.5, lateral=-0.5, angular=1.0)


class SbusTests(unittest.TestCase):
    def setUp(self):
        self.clock = 0
        self.serial = Mock()
        self.open_port = Mock(return_value=self.serial)
        self.rx = Receiver(SbusConfig(), open_port=self.open_port, clock=lambda: self.clock)

    def poll(self, data):
        self.serial.read.return_value = data
        return self.rx.poll()[0]

    def test_configuration_and_uart(self):
        path = Path(__file__).resolve().parents[1] / "config" / "sbus.yaml"
        self.assertEqual(SbusConfig(**yaml.safe_load(path.read_text(encoding="utf8"))),
                         SbusConfig())
        self.assertEqual(self.poll(DRIVE), MOVING)
        self.open_port.assert_called_once_with(
            port="/dev/ttyUSB0", baudrate=100000, bytesize=8, parity="E",
            stopbits=2, timeout=0, exclusive=True)
        for values in (dict(mode_channel=4), dict(linear_channel=0),
                       dict(lateral_channel=17), dict(max_lateral=-1.0),
                       dict(strict_flags=1), dict(deadzone_units=2000)):
            with self.assertRaises(ValueError):
                SbusConfig(**values)

    def test_all_channel_values_and_integer_calibration(self):
        ctl = SbusController(SbusConfig())
        parser = SbusParser()
        for step in range(2048):
            values = tuple((step + i * 97) % 2048 for i in range(16))
            wire = b"\x0f" + pack(values) + b"\x00\x00"
            parsed, = parser.feed(wire)
            sample = ctl.accept(*parsed, step / 100.0)
            self.assertEqual(sample.raw, values)
            expected = []
            for value in values:
                v = -2000 if value <= 326 else 2000 if value >= 1659 else (
                    int((value - 326) * 4000 / 1333) - 2000)
                expected.append(v if abs(v) > 50 else 0)
            self.assertEqual(sample.mapped, tuple(expected))
            self.assertEqual(sample.normalized, tuple(x / 2000 for x in expected))

    def test_deadzone_inclusive_and_mode_boundary(self):
        self.assertEqual([map_channel(v, SbusConfig()) for v in
                          (975, 976, 992, 993, 1009, 1010, 1024)],
                         [-53, 0, 0, 0, 0, 52, 94])
        self.assertEqual(self.poll(frame(mode=1009)), Output(True))
        self.assertEqual(self.poll(frame(mode=1010)), Output(True, True))
        self.assertEqual(self.poll(frame(mode=975, x=1659)), Output(True))

    def test_frame_splits_noise_invalid_footer_and_reset(self):
        for split in range(26):
            parser = SbusParser()
            stream = b"\x55\xf0" + MOVE[:split]
            self.assertEqual(parser.feed(stream) + parser.feed(MOVE[split:]),
                             [(0, MOVE[1:23])])
        parser = SbusParser()
        self.assertEqual(parser.feed(MOVE[:-1] + b"\x04" + HIGH), [(0, HIGH[1:23])])
        parser.feed(MOVE[:12])
        parser.reset()
        self.assertEqual(parser.feed(MOVE[12:]), [])
        self.assertEqual(self.poll(MOVE[:-1] + b"\x04"), Output())

    def test_rearm_and_mode_changes(self):
        self.assertEqual(self.poll(HIGH + MOVE), Output(True))
        self.assertEqual(self.poll(NEUTRAL + MOVE + HIGH), Output(True))
        self.assertEqual(self.poll(DRIVE), MOVING)
        self.assertEqual(self.poll(frame(mode=992, y=1659)), Output(True))
        self.assertEqual(self.poll(HIGH + MOVE), Output(True))
        self.assertEqual(self.poll(frame(mode=326) + HIGH + MOVE), MOVING)

    def test_all_status_bits_and_recovery(self):
        for flags in (1, 2, 4, 8, 12, 16, 128, 255):
            self.assertEqual(self.poll(DRIVE), MOVING)
            self.assertEqual(self.poll(frame(x=1659, flags=flags)), Output())
            self.assertEqual(self.poll(HIGH + MOVE), Output(True))
        self.assertEqual(self.poll(DRIVE + frame(flags=8) + MOVE), Output(True))
        self.assertTrue(self.rx.input_fault)
        self.poll(NEUTRAL)
        self.assertFalse(self.rx.input_fault)

    def test_digital_channel_opt_in_and_direction(self):
        cfg = SbusConfig(strict_flags=False, invert_linear=True, invert_angular=True,
                         max_lateral=0.0)
        ctl = SbusController(cfg)
        for flags, payload in SbusParser().feed(DRIVE):
            ctl.accept(3, payload, 0)
        self.assertEqual(ctl.output(0), Output(True, True, -0.5, -1.0, 0.0))
        for flags in (4, 8, 16):
            ctl.accept(flags, MOVE[1:23], 0)
            self.assertEqual(ctl.output(0), Output())

    def test_timeout_malformed_data_and_reconnect(self):
        self.assertEqual(self.poll(DRIVE), MOVING)
        self.clock = 0.14
        self.assertEqual(self.poll(MOVE[:-1] + b"\xff"), MOVING)
        self.clock = 0.15
        self.assertEqual(self.poll(b""), Output())
        self.assertEqual(self.poll(MOVE), Output(True))
        self.assertEqual(self.poll(DRIVE), MOVING)
        self.serial.read.side_effect = OSError("unplug")
        self.assertEqual(self.poll(b""), Output())
        self.serial.read.side_effect = None
        self.clock += 1.1
        self.assertEqual(self.poll(MOVE), Output(True))
