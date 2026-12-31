"""D4WD SBUS framing, calibrated channels and chassis mode interlock."""

from dataclasses import dataclass
from typing import List, Tuple

from .control import BaseConfig, Channels, Output
from .protocol import decode_channels


@dataclass(frozen=True)
class SbusConfig(BaseConfig):
    baudrate: int = 100000
    rc_timeout: float = 0.15
    channel_min: int = 326
    channel_max: int = 1659
    deadzone_units: int = 50
    lateral_channel: int = 1
    angular_channel: int = 4
    mode_channel: int = 10
    max_lateral: float = 0.5
    invert_lateral: bool = False
    invert_angular: bool = False
    strict_flags: bool = True

    def __post_init__(self):
        super().__post_init__()
        channels = (self.linear_channel, self.lateral_channel, self.angular_channel,
                    self.mode_channel)
        if not all(1 <= ch <= 16 for ch in channels) or len(set(channels)) != 4:
            raise ValueError("SBUS axes and mode must use four distinct channels in 1..16")
        if self.max_lateral < 0 or not 0 <= self.deadzone_units < 2000:
            raise ValueError("expected max_lateral >= 0 and deadzone_units in 0..1999")


class SbusParser:
    """Read standard D4WD frames. Each result is (flags, packed channels)."""

    def __init__(self):
        self._buf = bytearray()

    def reset(self):
        self._buf.clear()

    def feed(self, data: bytes) -> List[Tuple[int, bytes]]:
        buf = self._buf
        buf.extend(data)
        frames = []
        pos = 0
        while True:
            pos = buf.find(b"\x0f", pos)
            if pos < 0:
                buf.clear()
                break
            if len(buf) - pos < 25:
                del buf[:pos]
                break
            if buf[pos + 24] != 0:
                pos += 1  # A dropped byte may have shifted the next header.
                continue
            frames.append((buf[pos + 23], bytes(buf[pos + 1:pos + 23])))
            pos += 25
        return frames


def map_channel(raw: int, cfg: SbusConfig) -> int:
    """Match the STM32 integer operations, including division before offset."""
    span = cfg.channel_max - cfg.channel_min
    offset = min(span, max(0, raw - cfg.channel_min))
    value = (offset * 4000) // span - 2000
    return 0 if abs(value) <= cfg.deadzone_units else value


@dataclass(frozen=True)
class SbusChannels(Channels):
    mapped: Tuple[int, ...]
    flags: int


class SbusController:
    def __init__(self, config: SbusConfig):
        self.cfg = config
        self.reset()

    def reset(self):
        self._last_rc = None
        self._ready = False
        self._state = Output()

    def output(self, now: float) -> Output:
        if self._last_rc is not None and now - self._last_rc >= self.cfg.rc_timeout:
            self.reset()
        return self._state

    def accept(self, flags: int, payload: bytes, now: float) -> SbusChannels:
        self.output(now)  # Disarm before processing the first frame after a gap.
        cfg = self.cfg
        raw = decode_channels(payload)
        mapped = tuple(map_channel(value, cfg) for value in raw)
        axes = tuple(v / 2000.0 for v in mapped)
        sample = SbusChannels(raw, axes, mapped, flags)

        # D4WD rejects any nonzero status. Optionally allow digital CH17/18
        # only. Lost frame, failsafe and reserved flags always inhibit motion.
        if flags & (0xFF if cfg.strict_flags else 0xFC):
            self.reset()
            return sample

        self._last_rc = now
        x = axes[cfg.linear_channel - 1]
        y = axes[cfg.lateral_channel - 1]
        z = axes[cfg.angular_channel - 1]
        centered = x == y == z == 0.0
        if mapped[cfg.mode_channel - 1] <= 0:
            self._ready = centered
            self._state = Output(connected=True)
        else:
            enabled = self._state.enabled or (self._ready and centered)
            self._ready = False
            self._state = Output(connected=True)
            if enabled:
                self._state = Output(
                    connected=True, enabled=True,
                    linear=(-x if cfg.invert_linear else x) * cfg.max_linear,
                    lateral=(-y if cfg.invert_lateral else y) * cfg.max_lateral,
                    angular=(-z if cfg.invert_angular else z) * cfg.max_angular,
                )
        return sample
