#!/usr/bin/env python3
"""Exercise control.launch with a private ROS master and a simulated SBUS UART."""

import os
import queue
import tempfile
import time

from ros_smoke import isolated_master, process, sbus_frame, virtual_uart


THROTTLE, STEERING, MODE, SPEED, DEADMAN = 3, 1, 10, 9, 6
STOP, MANUAL, AUTO = 0, 1, 2
ZERO = (0.0,) * 6
STICK = (0.25, 0, 0, 0, 0, 0.5)
REVERSE = tuple(-v for v in STICK)
NAV = (0.125, 0, 0, 0, 0, -0.25)
INTERLOCKS = ("/emergency_stop", "/chassis_fault", "/stop_request")


def channels(switch, move, held):
    low, center, high = 326, 992, 1659
    raw = [center] * 16
    raw[MODE - 1] = (low, center, high)[switch]
    raw[SPEED - 1] = low
    raw[DEADMAN - 1] = high if held else low
    if move:
        raw[THROTTLE - 1], raw[STEERING - 1] = (high, low) if move > 0 else (low, high)
    return tuple(raw)


def check_transition(label, samples, before, after, ramp):
    """Inspect every output, including those between the steady-state checks."""
    if not ramp:
        # Delivery of the stop input is asynchronous. Allow the old command
        # until the switch to zero, but never a ramp or a nonzero tail.
        first_zero = samples.index(ZERO)
        if any(v != before for v in samples[:first_zero]) or any(
                v != ZERO for v in samples[first_zero:]):
            raise AssertionError(f"{label}: expected immediate stop, got {samples}")
        return

    # Check shape, not callback times: scheduler jitter can batch ROS messages.
    for axis, name in ((0, "linear.x"), (5, "angular.z")):
        start, goal = before[axis], after[axis]
        values = [start] + [v[axis] for v in samples]
        direction = 1 if goal > start else -1
        if (len(set(values) - {start, goal}) < 3
                or any((b - a) * direction < 0 for a, b in zip(values, values[1:]))
                or (start * goal < 0 and 0.0 not in values)):
            raise AssertionError(f"{label}: invalid {name} ramp {values}")


def check_graph(rospy):
    code, message, state = rospy.get_master().getSystemState()
    if code != 1:
        raise RuntimeError(message)
    publishers, subscribers = dict(state[0]), dict(state[1])
    nodes = []
    for topic in ("/sbus/joy", "/cmd_vel_manual", "/cmd_vel"):
        owners = publishers.get(topic, [])
        if len(owners) != 1:
            raise AssertionError(f"expected one publisher of {topic}, got {owners}")
        nodes.append(owners[0])
    _, converter, arbiter = nodes
    if (len(set(nodes)) != 3 or publishers.get("/cmd_vel_rc")
            or converter not in subscribers.get("/sbus/joy", [])
            or arbiter not in subscribers.get("/cmd_vel_manual", [])
            or arbiter not in subscribers.get("/cmd_vel_nav", [])):
        raise AssertionError(f"unexpected control.launch wiring: {state[:2]}")
    print(f"PASS /cmd_vel has one publisher, {arbiter}, subscribed to both sources", flush=True)


def run_test(uart, launch):
    import rospy
    from geometry_msgs.msg import Twist
    from std_msgs.msg import Bool, UInt8, UInt16MultiArray

    received = queue.Queue()

    def receive(msg, key):
        if isinstance(msg, Twist):
            value = (msg.linear.x, msg.linear.y, msg.linear.z,
                     msg.angular.x, msg.angular.y, msg.angular.z)
        elif key == "raw":
            value = tuple(msg.data)
        else:
            value = msg.data
        received.put((time.monotonic(), key, value))

    topics = (
        ("/cmd_vel", Twist, "output"),
        ("/cmd_vel_manual", Twist, "manual"),
        ("/rc/deadman", Bool, "deadman"),
        ("/rc/manual_enabled", Bool, "enabled"),
        ("/rc/mode", UInt8, "mode"),
        ("/rc/stop_selected", Bool, "stop_selected"),
        ("/sbus/connected", Bool, "connected"),
        ("/sbus/channels_raw", UInt16MultiArray, "raw"),
    )
    subscriptions = [rospy.Subscriber(topic, kind, receive, key, queue_size=50)
                     for topic, kind, key in topics]
    navigation = rospy.Publisher("/cmd_vel_nav", Twist, queue_size=1)
    safety = {}
    previous = ZERO

    def check(label, switch, output=ZERO, *, move=False, held=False, locked=False,
              nav=NAV, active=(), stay_stopped=False, ramp=False, timeout=2.0):
        nonlocal previous
        samples = []
        goal = Twist()
        if nav is not None:
            goal.linear.x, goal.angular.z = nav[0], nav[-1]
        connected = switch is not None
        mode = switch if connected and not locked else STOP
        stick = REVERSE if move < 0 else STICK
        expected = dict(output=output, connected=connected, mode=mode, deadman=held,
                        stop_selected=switch == STOP and not move,
                        enabled=mode == MANUAL, manual=stick if mode == MANUAL and move else ZERO)
        if connected:
            expected["raw"] = channels(switch, move, held)
            wire = sbus_frame(expected["raw"])
        latest = {}
        last_complete = {}
        start = time.monotonic()
        matches = 0
        while time.monotonic() - start < timeout:
            if launch.poll() is not None:
                raise RuntimeError(f"control.launch exited during {label}")
            for name, publisher in safety.items():
                publisher.publish(Bool(data=name in active))
            if nav is not None:
                navigation.publish(goal)
            if connected:
                uart.write(wire)
            time.sleep(0.02)
            while not received.empty():
                stamp, key, value = received.get_nowait()
                if stamp < start:
                    continue
                if key == "output":
                    samples.append(value)
                    if stay_stopped and value != ZERO:
                        raise AssertionError(f"{label}: unexpected motion {value}")
                latest[key] = value
            # Require repeated fresh samples of the entire chain. In particular
            # a stale zero immediately after clearing a fault cannot pass.
            if expected.keys() <= latest.keys():
                last_complete = latest.copy()
                matches = matches + 1 if latest == expected else 0
                if matches >= 5 and time.monotonic() - start >= 0.20:
                    if ramp or (previous != ZERO and output == ZERO):
                        check_transition(label, samples, previous, output, ramp)
                    previous = output
                    print(f"PASS {label}", flush=True)
                    return
                latest.clear()
        raise AssertionError(f"{label}: expected {expected}, got {last_complete or latest}")

    try:
        # No external safety publishers initially. Navigation is live throughout
        # the manual checks, so an accidental navigation fallback is observable.
        check("startup with no radio", None, stay_stopped=True, timeout=15)
        check("auto locked at startup", AUTO, locked=True, stay_stopped=True)
        check_graph(rospy)
        check("neutral stop", STOP, stay_stopped=True)
        check("manual at neutral", MANUAL, stay_stopped=True)
        check("manual command without deadman", MANUAL, move=True, stay_stopped=True)
        check("recenter before holding deadman", MANUAL, stay_stopped=True)
        check("hold deadman at neutral", MANUAL, held=True, stay_stopped=True)
        check("manual ramp overrides live navigation", MANUAL, STICK, move=True, held=True, ramp=True)
        check("manual reversal through zero", MANUAL, REVERSE, move=-1, held=True, ramp=True)
        check("manual neutral deceleration", MANUAL, held=True, ramp=True)
        check("manual restart ramp", MANUAL, STICK, move=True, held=True, ramp=True)
        check("release stops manual motion", MANUAL, move=True)
        check("stop blocks both sources", STOP, move=True, stay_stopped=True)
        check("neutral stop after motion", STOP, stay_stopped=True)
        check("auto ramps navigation without deadman", AUTO, NAV, move=True, ramp=True)
        faster = tuple(v * 2 for v in NAV)
        check("navigation nonzero acceleration", AUTO, faster, nav=faster, ramp=True)
        check("navigation nonzero deceleration", AUTO, NAV, ramp=True)
        check("navigation explicit zero stops immediately", AUTO, nav=ZERO)
        check("navigation restarts from zero", AUTO, NAV, ramp=True)
        check("navigation timeout while radio remains live", AUTO, nav=None)
        check("stop after navigation timeout", STOP, nav=None, stay_stopped=True)

        for name in INTERLOCKS:
            safety[name] = rospy.Publisher(name, Bool, queue_size=1)
        for name in INTERLOCKS:
            check(f"navigation before {name}", AUTO, NAV)
            check(f"{name} stops navigation", AUTO, active=(name,))
            check(f"clearing {name} alone cannot restart", AUTO, stay_stopped=True)
            check(f"neutral reset after {name}", STOP, stay_stopped=True)

        check("manual ready", MANUAL, held=True)
        check("manual moving", MANUAL, STICK, move=True, held=True)
        check("emergency stop beats manual", MANUAL, move=True, held=True, active=INTERLOCKS[:1])
        check("manual cannot restart on clear", MANUAL, move=True, held=True, stay_stopped=True)
        check("off-center stop is not a reset", STOP, move=True, stay_stopped=True)
        check("auto remains blocked", AUTO, locked=True, stay_stopped=True)
        check("reset after emergency stop", STOP, stay_stopped=True)
        check("navigation before radio loss", AUTO, NAV)
        check("radio silence overrides live navigation", None)
        check("radio recovery does not resume auto", AUTO, locked=True, stay_stopped=True)
        check("neutral stop to rearm", STOP, stay_stopped=True)
        check("navigation restored", AUTO, NAV)
        check("final stop", STOP)
    finally:
        for endpoint in subscriptions + [navigation] + list(safety.values()):
            endpoint.unregister()


if __name__ == "__main__":
    with isolated_master(), tempfile.TemporaryDirectory() as directory:
        import rospy

        rospy.init_node("arbiter_test")
        port = os.path.join(directory, "sbus")
        try:
            with virtual_uart(port) as master, process(
                    "roslaunch", "--wait", "crsf_ros", "control.launch", f"port:={port}") as node:
                run_test(master, node)
        finally:
            rospy.signal_shutdown("test finished")
