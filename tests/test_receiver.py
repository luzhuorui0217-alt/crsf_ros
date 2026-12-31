import unittest
from unittest.mock import Mock

import serial

from crsf_ros.control import Config, Output
from crsf_ros.receiver import Receiver, TermiosError


LOW = bytes.fromhex("c81816e0031ff8c0c70af0810f7ce0031ff8c0073ef0810f7c33")
HIGH = bytes.fromhex("c81816e0031ff8c03771f0810f7ce0031ff8c0073ef0810f7c77")
MOVE = bytes.fromhex("c81816ac9838f8c03771f0810f7ce0031ff8c0073ef0810f7cfa")
DRIVE = LOW + HIGH + MOVE


class ReceiverTests(unittest.TestCase):
    def setUp(self):
        self.now = 0.0
        self.port = Mock()
        self.open_port = Mock(return_value=self.port)
        self.rx = Receiver(Config(), open_port=self.open_port, clock=lambda: self.now)

    def poll(self, now, data):
        self.now = now
        self.port.read.return_value = data
        return self.rx.poll()

    def test_serial_settings_and_multiple_frames(self):
        self.assertEqual(self.poll(0, LOW[:4]), (Output(), None))
        self.open_port.assert_called_once_with(
            port="/dev/ttyUSB0", baudrate=420000, bytesize=8, parity="N",
            stopbits=1, timeout=0, exclusive=True)
        state, sample = self.poll(0.02, DRIVE[4:])
        self.assertEqual(state, Output(True, True, 0.5, 1.0))
        self.assertEqual(sample.raw[:2], (172, 1811))
        self.assertEqual(self.poll(0.04, b""), (state, None))

    def test_device_unplug_and_reopen(self):
        self.assertTrue(self.poll(0, DRIVE + LOW[:10])[0].enabled)
        self.port.read.side_effect = serial.SerialException("unplug")
        self.assertEqual(self.poll(0.01, b""), (Output(), None))
        self.port.close.assert_called_once()
        self.assertEqual(self.rx.error, "unplug")
        self.port.read.side_effect = None
        self.poll(0.5, b"")
        self.assertEqual(self.open_port.call_count, 1)
        self.assertEqual(self.poll(1.02, LOW[10:] + HIGH + MOVE)[0], Output(True))
        self.assertIsNone(self.rx.error)
        self.assertEqual(self.open_port.call_count, 2)
        self.assertTrue(self.poll(1.04, DRIVE)[0].enabled)

    def test_open_failure_and_retry(self):
        self.open_port.side_effect = [OSError("busy"), self.port]
        self.assertEqual(self.poll(0, b""), (Output(), None))
        self.assertEqual(self.rx.error, "busy")
        self.assertTrue(self.poll(1.1, DRIVE)[0].enabled)

    def test_unplug_during_input_flush(self):
        self.port.reset_input_buffer.side_effect = [TermiosError("unplug"), None]
        self.assertEqual(self.poll(0, b""), (Output(), None))
        self.port.close.assert_called_once()
        self.assertTrue(self.poll(1.1, DRIVE)[0].enabled)

    def test_discard_backlog_and_stale_commands(self):
        self.assertTrue(self.poll(0, DRIVE)[0].enabled)
        self.assertEqual(self.poll(0.5, DRIVE), (Output(), None))
        self.assertEqual(self.poll(0.51, MOVE)[0], Output(True))
        self.assertTrue(self.poll(0.52, DRIVE)[0].enabled)
        self.assertEqual(self.poll(0.53, DRIVE.ljust(self.rx.MAX_READ, b"\x00")),
                         (Output(), None))
        self.assertEqual(self.port.reset_input_buffer.call_count, 3)

    def test_corrupt_stream_does_not_refresh_watchdog(self):
        self.assertTrue(self.poll(0, DRIVE)[0].enabled)
        bad = MOVE[:-1] + b"\x00"
        for i in range(1, 15):
            self.assertTrue(self.poll(i * 0.02, bad)[0].enabled)
        self.assertEqual(self.poll(0.31, bad), (Output(), None))

    def test_pyserial_binary_loopback(self):
        def loopback(**options):
            options.pop("port")
            return serial.serial_for_url("loop://", **options)

        rx = Receiver(Config(), open_port=loopback, clock=lambda: self.now)
        self.addCleanup(rx.close)
        rx.poll()
        rx._port.write(DRIVE)
        state, sample = rx.poll()
        self.assertEqual(state, Output(True, True, 0.5, 1.0))
        self.assertEqual(len(sample.normalized), 16)
