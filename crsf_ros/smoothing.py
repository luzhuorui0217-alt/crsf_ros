"""Rate-limit permitted Twist commands without delaying protective stops."""

import math

from .arbiter import ArbiterConfig, Decision, ZERO


def _ramp(previous, target, accel, decel, dt):
    """Limit a three-component velocity vector, snapping exactly to its goal."""
    # A reversing component must publish zero before changing sign. Braking
    # a negative velocity also uses the deceleration limit.
    goal = tuple(0.0 if old < 0 < new or new < 0 < old else new
                 for old, new in zip(previous, target))
    delta = tuple(new - old for old, new in zip(previous, goal))
    # Measure each change in seconds at its rate limit. Bound the norm
    # across axes so a diagonal command cannot multiply the acceleration.
    times = tuple(d / (accel if abs(new) > abs(old) else decel)
                  for d, old, new in zip(delta, previous, goal))
    stopping = math.hypot(*(t for t, g in zip(times, goal) if g == 0))
    moving = math.hypot(*(t for t, g in zip(times, goal) if g != 0))
    duration = math.hypot(stopping, moving)
    if duration <= dt:
        return goal
    stop_fraction = move_fraction = dt / duration
    if 0 < stopping < moving:
        # A constantly changing lateral target must not keep a reversing
        # component just above zero forever. Reserve half the squared budget
        # for braking, returning any unused amount to the other components.
        brake_dt = min(stopping, dt / math.sqrt(2))
        stop_fraction = brake_dt / stopping
        move_fraction = math.sqrt(dt * dt - brake_dt * brake_dt) / moving
    return tuple(old + d * (stop_fraction if g == 0 else move_fraction)
                 for old, d, g in zip(previous, delta, goal))


class VelocitySmoother:
    """Use the last published command as the starting point of each step."""

    def __init__(self, config: ArbiterConfig):
        self.cfg = config
        self._last_time = None
        self._last_velocity = ZERO

    def step(self, decision: Decision, now: float) -> Decision:
        previous_time = self._last_time
        self._last_time = now
        target = decision.velocity
        source = decision.reason

        # Only live, selected inputs may ramp. Never interpolate through a
        # stop, an expired command, a source handover or an invalid input.
        # move_base also sends a zero Twist on failures, so honor it directly.
        if source not in ("manual", "nav") or (source == "nav" and target == ZERO):
            self._last_velocity = ZERO
            return Decision(source)

        elapsed = 0.0 if previous_time is None else now - previous_time
        timeout = self.cfg.manual_timeout if source == "manual" else self.cfg.nav_timeout
        if not 0 <= elapsed < min(self.cfg.rc_timeout, timeout):
            self._last_velocity = ZERO
            return Decision("output_gap")

        # Allow normal scheduler jitter, but don't catch up a delayed loop in
        # one large jump. Repeated timestamps must not advance the ramp.
        dt = min(elapsed, 2.0 / self.cfg.publish_rate)
        last = self._last_velocity
        linear = _ramp(last[:3], target[:3], self.cfg.linear_accel, self.cfg.linear_decel, dt)
        angular = _ramp(last[3:], target[3:], self.cfg.angular_accel, self.cfg.angular_decel, dt)
        self._last_velocity = linear + angular
        return Decision(source, self._last_velocity)
