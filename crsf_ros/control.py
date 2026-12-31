"""Map receiver data to planar velocity using a monotonic watchdog."""

import math
from dataclasses import dataclass, fields
from typing import Optional, Tuple

from .protocol import LINK_STATISTICS, RC_CHANNELS, decode_channels, link_quality


@dataclass(frozen=True)
class BaseConfig:
    port: str = "/dev/ttyUSB0"
    baudrate: int = 420000
    publish_rate: float = 50.0
    rc_timeout: float = 0.30
    channel_min: int = 172
    channel_max: int = 1811
    linear_channel: int = 2
    angular_channel: int = 1
    invert_linear: bool = False
    invert_angular: bool = True
    max_linear: float = 0.5
    max_angular: float = 1.0

    def __post_init__(self):
        for field in fields(self):
            value = getattr(self, field.name)
            if field.type is float:
                if type(value) not in (int, float) or not math.isfinite(value):
                    raise ValueError(field.name + " must be a finite number")
            elif type(value) is not field.type:
                raise ValueError("invalid type for " + field.name)
        if not self.port.strip() or self.baudrate <= 0:
            raise ValueError("set a serial port path and a positive baudrate")
        if not 1 <= self.publish_rate <= 500:
            raise ValueError("publish_rate must be in [1, 500] Hz")
        if self.rc_timeout <= 1.0 / self.publish_rate:
            raise ValueError("rc_timeout must exceed one publishing period")
        if not 0 <= self.channel_min < self.channel_max <= 2047:
            raise ValueError("expected 0 <= channel_min < channel_max <= 2047")
        if min(self.max_linear, self.max_angular) < 0:
            raise ValueError("speed limits must be nonnegative")


@dataclass(frozen=True)
class Config(BaseConfig):
    """CRSF configuration."""
    link_timeout: float = 1.0
    require_link_stats: bool = False
    channel_mid: int = 992
    enable_channel: int = 5
    deadzone: float = 0.05

    def __post_init__(self):
        super().__post_init__()
        if self.link_timeout <= 1.0 / self.publish_rate:
            raise ValueError("link_timeout must exceed one publishing period")
        if not 0 <= self.channel_min < self.channel_mid < self.channel_max <= 2047:
            raise ValueError("expected 0 <= channel_min < channel_mid < channel_max <= 2047")
        channels = (self.linear_channel, self.angular_channel, self.enable_channel)
        if not all(1 <= ch <= 16 for ch in channels[:2]) or not 0 <= channels[2] <= 16:
            raise ValueError("use CH1-16, or 0 to omit the enable switch")
        if len(set(channels)) != 3:
            raise ValueError("linear, angular and enable channels must be distinct")
        if not 0 <= self.deadzone < 1:
            raise ValueError("expected deadzone in [0, 1)")


def normalize(raw: int, cfg: Config) -> float:
    offset = raw - cfg.channel_mid
    span = (cfg.channel_max - cfg.channel_mid if offset >= 0
            else cfg.channel_mid - cfg.channel_min)
    return max(-1.0, min(1.0, offset / span))


def apply_deadzone(axis: float, width: float) -> float:
    if abs(axis) <= width:
        return 0.0
    return math.copysign((abs(axis) - width) / (1.0 - width), axis)


@dataclass(frozen=True)
class Output:
    connected: bool = False
    enabled: bool = False
    linear: float = 0.0
    angular: float = 0.0
    lateral: float = 0.0


@dataclass(frozen=True)
class Channels:
    raw: Tuple[int, ...]
    normalized: Tuple[float, ...]


class Controller:
    def __init__(self, config: Config):
        self.cfg = config
        self._watch_link = config.require_link_stats
        self.reset()

    def reset(self):
        # Once this receiver has sent statistics, never silently downgrade to
        # RC-only operation after a dropout or a serial device reconnect.
        self._last_good_link = None
        self._disarm()

    def _disarm(self):
        self._last_rc = None
        self._ready = False
        self._output = Output()

    def _link_ok(self, now: float) -> bool:
        return not self._watch_link or (
            self._last_good_link is not None
            and now - self._last_good_link < self.cfg.link_timeout
        )

    def output(self, now: float) -> Output:
        if (not self._link_ok(now) or self._last_rc is None
                or now - self._last_rc >= self.cfg.rc_timeout):
            self._disarm()
        return self._output

    def accept(self, kind: int, payload: bytes, now: float) -> Optional[Channels]:
        # Expire the old state *before* accepting a new frame after a gap.
        self.output(now)
        try:
            if kind == LINK_STATISTICS:
                quality = link_quality(payload)
                self._watch_link = True
                if quality == 0:
                    self._last_good_link = None
                    self._disarm()
                else:
                    self._last_good_link = now
                return None
            if kind != RC_CHANNELS:
                return None
            raw = decode_channels(payload)
        except ValueError:
            return None

        cfg = self.cfg
        axes = tuple(normalize(value, cfg) for value in raw)
        if self._link_ok(now):
            self._last_rc = now
            x = apply_deadzone(axes[cfg.linear_channel - 1], cfg.deadzone)
            z = apply_deadzone(axes[cfg.angular_channel - 1], cfg.deadzone)
            centered = x == 0.0 and z == 0.0
            enabled = self._output.enabled
            if cfg.enable_channel:
                switch = axes[cfg.enable_channel - 1]
                if switch <= 0.5:
                    enabled = False
                    # A three-position switch may pass through the middle.
                    self._ready = centered and (switch < -0.5 or self._ready)
                elif not enabled:
                    enabled = self._ready and centered
                    self._ready = False
            else:
                enabled = enabled or centered
            linear = (-x if cfg.invert_linear else x) * cfg.max_linear
            angular = (-z if cfg.invert_angular else z) * cfg.max_angular
            self._output = (Output(True, True, linear, angular) if enabled
                            else Output(connected=True))
        return Channels(raw, axes)
