"""Exclusive, fail-closed selection of fresh manual or navigation Twist input."""

import math
from dataclasses import dataclass, fields
from typing import Tuple

from .manual import Mode

ZERO = (0.0,) * 6
STOP_SIGNALS = ("emergency_stop", "chassis_fault", "stop_request")
RC_SIGNALS = ("connected", "mode", "manual_enabled", "deadman", "stop_selected")


@dataclass(frozen=True)
class ArbiterConfig:
    publish_rate: float = 50.0
    rc_timeout: float = 0.20
    manual_timeout: float = 0.15
    nav_timeout: float = 0.50
    linear_accel: float = 0.50
    linear_decel: float = 1.00
    angular_accel: float = 1.00
    angular_decel: float = 2.00

    def __post_init__(self):
        for field in fields(self):
            value = getattr(self, field.name)
            if type(value) not in (int, float) or not math.isfinite(value):
                raise ValueError(field.name + " must be a finite number")
        if not 1 <= self.publish_rate <= 500:
            raise ValueError("publish_rate must be in [1, 500] Hz")
        if min(self.rc_timeout, self.manual_timeout, self.nav_timeout) <= 1 / self.publish_rate:
            raise ValueError("all timeouts must exceed one publishing period")
        if min(self.linear_accel, self.linear_decel, self.angular_accel, self.angular_decel) <= 0:
            raise ValueError("acceleration and deceleration limits must be positive")


@dataclass(frozen=True)
class Decision:
    reason: str
    velocity: Tuple[float, ...] = ZERO


class VelocityArbiter:
    """All times are monotonic receipt times. The caller serializes callbacks."""

    def __init__(self, cfg: ArbiterConfig):
        self.cfg = cfg
        self._rc = {}
        self._active_stops = set()
        self.stop_latched = False
        self._source = None
        self._pending_zero = None
        self._discard("waiting_command")

    def _discard(self, reason):
        self._velocity = None
        self._received = None
        self._missing = reason

    def _fresh(self, key, now):
        if key in self._rc:
            value, stamp = self._rc[key]
            if 0 <= now - stamp < self.cfg.rc_timeout:
                return value
        return None

    def _select(self, now):
        for signal in STOP_SIGNALS:
            if signal in self._active_stops:
                return None, signal
        if self.stop_latched:
            return None, "stop_latched"
        if not self._fresh("connected", now):
            return None, "rc_disconnected"
        mode = self._fresh("mode", now)
        if mode is None:
            return None, "mode_timeout"
        if mode == Mode.STOP:
            return None, "stop"
        if mode == Mode.AUTO:
            return "nav", "nav"
        if mode != Mode.MANUAL:
            return None, "invalid_mode"
        if not self._fresh("manual_enabled", now):
            return None, "manual_disabled"
        if not self._fresh("deadman", now):
            return None, "deadman_released"
        return "manual", "manual"

    def _refresh(self, now):
        source, reason = self._select(now)
        if self._source != source:
            # Never replay a command received before release, a source change
            # or an interlock. Even a short interruption gets a zero cycle.
            if self._source is not None:
                self._pending_zero = "switching"
            self._source = source
            self._discard("waiting_command")
        return reason

    def signal(self, key, value, now):
        # First expire previous permissions, even if the timer has not fired.
        self._refresh(now)
        if key in STOP_SIGNALS:
            if value:
                self._active_stops.add(key)
                self.stop_latched = True
            else:
                self._active_stops.discard(key)
        elif key in RC_SIGNALS:
            self._rc[key] = (value, now)
            # Only a new, physical, centered STOP received after every fault
            # has cleared can unlock. Invalid input also reports mode zero.
            if (key == "stop_selected" and value and not self._active_stops
                    and self._fresh("connected", now)
                    and self._fresh("mode", now) == Mode.STOP):
                self.stop_latched = False
        else:
            raise ValueError("unknown arbiter signal: " + key)
        self._refresh(now)

    def command(self, source, velocity, now):
        self._refresh(now)
        if source not in ("manual", "nav") or source != self._source:
            return
        if len(velocity) != 6 or not all(math.isfinite(v) for v in velocity):
            self._discard("invalid_command")
            self._pending_zero = "switching"
            return
        # A newer target can arrive before the next output tick. Preserve
        # one zero cycle for a gap or an explicit navigation stop.
        if self._expired(now):
            self._pending_zero = source + "_timeout"
        self._velocity = tuple(velocity)
        self._received = now
        if source == "nav" and self._velocity == ZERO and not self._pending_zero:
            self._pending_zero = "nav"

    def _expired(self, now):
        timeout = self.cfg.manual_timeout if self._source == "manual" else self.cfg.nav_timeout
        return self._received is not None and not 0 <= now - self._received < timeout

    def output(self, now):
        reason = self._refresh(now)
        pending = self._pending_zero
        self._pending_zero = None
        if self._source is None:
            return Decision(reason)
        if self._expired(now):
            self._discard(self._source + "_timeout")
        if self._velocity is None:
            return Decision(self._missing)
        if pending:
            return Decision(pending)
        return Decision(reason, self._velocity)
