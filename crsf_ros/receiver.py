"""Nonblocking serial I/O and recovery, independent of the ROS clock."""

import time

import serial

try:
    from termios import error as TermiosError
except ImportError:  # pySerial loopback tests on Windows
    TermiosError = OSError

from .control import BaseConfig, Controller
from .protocol import Parser
from .sbus import SbusConfig, SbusController, SbusParser


class Receiver:
    RETRY_SECONDS = 1.0
    MAX_READ = 4095  # Linux noncanonical tty input buffer capacity

    def __init__(self, config: BaseConfig, addresses=(0xC8, 0x00), *,
                 open_port=serial.Serial, clock=time.monotonic):
        self.cfg = config
        if isinstance(config, SbusConfig):
            self.parser = SbusParser()
            self.controller = SbusController(config)
            self._parity = serial.PARITY_EVEN
            self._stopbits = serial.STOPBITS_TWO
        else:
            self.parser = Parser(addresses)
            self.controller = Controller(config)
            self._parity = serial.PARITY_NONE
            self._stopbits = serial.STOPBITS_ONE
        self._open = open_port
        self._clock = clock
        self._port = None
        self._next_attempt = 0.0
        self._last_poll = None
        self.error = None
        self.input_fault = False

    def close(self):
        self.parser.reset()
        self.controller.reset()
        if self._port is not None:
            try:
                self._port.close()
            except (OSError, TermiosError):
                pass
            self._port = None

    def poll(self):
        """Return the latest output and at most one new channel sample."""
        now = self._clock()
        sample = None
        self.input_fault = False
        try:
            if self._port is None and now >= self._next_attempt:
                self._port = self._open(
                    port=self.cfg.port, baudrate=self.cfg.baudrate,
                    bytesize=serial.EIGHTBITS, parity=self._parity,
                    stopbits=self._stopbits, timeout=0, exclusive=True,
                )
                self._port.reset_input_buffer()
                self._last_poll = self._clock()
                self.error = None
            if self._port is not None:
                data = self._port.read(self.MAX_READ)
                now = self._clock()
                # UART data has no receiver-side timestamp. Never treat queued
                # commands as fresh after a process stall or buffer overload.
                if (now - self._last_poll >= self.cfg.rc_timeout
                        or len(data) >= self.MAX_READ):
                    self._port.reset_input_buffer()
                    self.parser.reset()
                    self.controller.reset()
                else:
                    for kind, payload in self.parser.feed(data):
                        update = self.controller.accept(kind, payload, now)
                        if update is not None:
                            # A later good frame in this read must not mask an
                            # earlier failsafe from the downstream controller.
                            if not self.controller.output(now).connected:
                                self.input_fault = True
                            sample = update
                self._last_poll = now
        except (OSError, ValueError, serial.SerialException, TermiosError) as exc:
            self.close()
            self._next_attempt = self._clock() + self.RETRY_SECONDS
            self.error = str(exc)
            sample = None
        return self.controller.output(self._clock()), sample
