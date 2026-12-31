"""Map normalized SBUS axes to manual Twist commands, independent of ROS."""

import math
from dataclasses import dataclass, fields
from enum import IntEnum

from .control import apply_deadzone


class Mode(IntEnum):
    STOP = 0
    MANUAL = 1
    AUTO = 2


@dataclass(frozen=True)
class ManualConfig:
    linear_channel: int = 3
    steering_channel: int = 1
    mode_channel: int = 10
    speed_channel: int = 9
    deadman_channel: int = 6
    invert_linear: bool = False
    invert_steering: bool = True
    invert_mode: bool = False
    invert_speed: bool = False
    invert_deadman: bool = False
    low_linear: float = 0.25
    low_angular: float = 0.5
    high_linear: float = 0.5
    high_angular: float = 1.0
    deadzone: float = 0.05
    input_timeout: float = 0.15
    publish_rate: float = 50.0

    def __post_init__(self):
        for field in fields(self):
            value = getattr(self, field.name)
            if field.type is float:
                if type(value) not in (float, int) or not math.isfinite(value):
                    raise ValueError(field.name + " must be a finite number")
            elif type(value) is not field.type:
                raise ValueError("invalid type for " + field.name)
        channels = (self.linear_channel, self.steering_channel,
                    self.mode_channel, self.speed_channel, self.deadman_channel)
        if len(set(channels)) != 5 or not all(1 <= ch <= 16 for ch in channels):
            raise ValueError("use five distinct channels in CH1..CH16")
        if not (0 <= self.low_linear <= self.high_linear
                and 0 <= self.low_angular <= self.high_angular):
            raise ValueError("expected 0 <= low <= high for both speed limits")
        if not 0 <= self.deadzone < 1:
            raise ValueError("deadzone must be in [0, 1)")
        if not 1 <= self.publish_rate <= 500 or self.input_timeout <= 1 / self.publish_rate:
            raise ValueError("use 1..500 Hz and an input_timeout longer than one period")


@dataclass(frozen=True)
class Command:
    mode: Mode = Mode.STOP
    high_speed: bool = False
    enabled: bool = False
    linear: float = 0.0
    angular: float = 0.0


class ManualController:
    def __init__(self, config: ManualConfig):
        self.cfg = config
        self.reset()

    def reset(self):
        self._last_input = None
        self._stop_seen = False
        self.deadman = False
        self.stop_selected = False
        self._command = Command()

    def output(self, now: float) -> Command:
        if self._last_input is not None and now - self._last_input >= self.cfg.input_timeout:
            self.reset()
        return self._command

    def update(self, axes, connected: bool, now: float, age: float = 0.0):
        # Expire before accepting new data even if the publishing loop stalled.
        self.output(now)
        if (not connected or not 0 <= age < self.cfg.input_timeout or len(axes) != 16
                or not all(math.isfinite(x) and -1.0 <= x <= 1.0 for x in axes)):
            self.reset()
            return
        # Time in the transport queue consumes the same freshness budget.
        self._last_input = now - age
        cfg = self.cfg

        def axis(channel, inverted):
            value = axes[channel - 1]
            return -value if inverted else value

        throttle = apply_deadzone(axis(cfg.linear_channel, cfg.invert_linear), cfg.deadzone)
        steering = apply_deadzone(axis(cfg.steering_channel, cfg.invert_steering), cfg.deadzone)
        centered = throttle == steering == 0.0
        selector = axis(cfg.mode_channel, cfg.invert_mode)
        fast = axis(cfg.speed_channel, cfg.invert_speed) > 0.5
        self.deadman = axis(cfg.deadman_channel, cfg.invert_deadman) > 0.5
        # A reported STOP caused by a fault is not an operator reset.
        self.stop_selected = selector <= -0.5 and centered

        # Require an explicit neutral STOP after startup, signal loss or timeout.
        if selector <= -0.5:
            self._stop_seen = centered
            self._command = Command(high_speed=fast)
        elif not self._stop_seen:
            self._command = Command(high_speed=fast)
        elif selector >= 0.5:
            self._command = Command(Mode.AUTO, fast)
        elif abs(selector) <= 0.25:
            # Entering MANUAL with a deflected stick keeps the output at zero
            # until both sticks are neutral, including transitions from AUTO.
            enabled = self._command.enabled or centered
            linear_limit = cfg.high_linear if fast else cfg.low_linear
            angular_limit = cfg.high_angular if fast else cfg.low_angular
            self._command = Command(
                Mode.MANUAL, fast, enabled,
                throttle * linear_limit if enabled else 0.0,
                steering * angular_limit if enabled else 0.0,
            )
        else:
            # An ambiguous switch position cannot select manual or autonomous control.
            self._command = Command(high_speed=fast)
