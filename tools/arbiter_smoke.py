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
NAV = (0.125, 0, 0, 0, 0, -0.25)
INTERLOCKS = ("/emergency_stop", "/chassis_fault", "/stop_request")


def channels(switch, move, held):
    low, center, high = 326, 992, 1659
    raw = [center] * 16
    raw[MODE - 1] = (low, center, high)[switch]
    raw[SPEED - 1] = low
    raw[DEADMAN - 1] = high if held else low
    if move:
        raw[THROTTLE - 1] = high
        raw[STEERING - 1] = low
    return tuple(raw)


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
    subscriptions = [rospy.Subscriber(topic, kind, receive, key, queue_size=5)
                     for topic, kind, key in topics]
    navigation = rospy.Publisher("/cmd_vel_nav", Twist, queue_size=1)
    goal = Twist()
    goal.linear.x, goal.angular.z = NAV[0], NAV[-1]
    safety = {}

    def check(label, switch, output=ZERO, *, move=False, held=False, locked=False,
              nav=True, active=(), stay_stopped=False, timeout=2.0):
        connected = switch is not None
        mode = switch if connected and not locked else STOP
        expected = dict(output=output, connected=connected, mode=mode, deadman=held,
                        stop_selected=switch == STOP and not move,
                        enabled=mode == MANUAL, manual=STICK if mode == MANUAL and move else ZERO)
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
            if nav:
                navigation.publish(goal)
            if connected:
                uart.write(wire)
            time.sleep(0.02)
            while not received.empty():
                stamp, key, value = received.get_nowait()
                if stamp < start:
                    continue
                if stay_stopped and key == "output" and value != ZERO:
                    raise AssertionError(f"{label}: unexpected motion {value}")
                latest[key] = value
            # Require repeated fresh samples of the entire chain. In particular
            # a stale zero immediately after clearing a fault cannot pass.
            if expected.keys() <= latest.keys():
                last_complete = latest.copy()
                matches = matches + 1 if latest == expected else 0
                if matches >= 5 and time.monotonic() - start >= 0.20:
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
        check("manual overrides live navigation", MANUAL, STICK, move=True, held=True)
        check("release stops manual motion", MANUAL, move=True)
        check("stop blocks both sources", STOP, move=True, stay_stopped=True)
        check("neutral stop after motion", STOP, stay_stopped=True)
        check("auto accepts navigation without deadman", AUTO, NAV, move=True)
        check("navigation timeout while radio remains live", AUTO, nav=False)
        check("stop after navigation timeout", STOP, nav=False, stay_stopped=True)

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
