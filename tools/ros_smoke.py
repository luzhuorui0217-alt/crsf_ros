#!/usr/bin/env python3
"""ROS Noetic PTY tests. Run all by default or pass 'crsf', 'sbus' or 'manual'."""

import argparse
import os
import pty
import signal
import socket
import subprocess
import tempfile
import time
import tty
import xmlrpc.client
from contextlib import contextmanager


# Fixed wire samples, independent of the driver's parser and CRC implementation.
LINK = bytes.fromhex("c8 0c 14 32 32 5a 0a 00 02 03 32 55 06 dd")
LOST = bytes.fromhex("c8 0c 14 32 32 00 0a 00 02 03 32 55 06 60")
LOW = bytes.fromhex(
    "c8 18 16 e0 03 1f f8 c0 c7 0a f0 81 0f 7c e0 03 1f f8 c0 07 3e f0 81 0f 7c 33")
HIGH = bytes.fromhex(
    "c8 18 16 e0 03 1f f8 c0 37 71 f0 81 0f 7c e0 03 1f f8 c0 07 3e f0 81 0f 7c 77")
MOVE = bytes.fromhex(
    "c8 18 16 ac 98 38 f8 c0 37 71 f0 81 0f 7c e0 03 1f f8 c0 07 3e f0 81 0f 7c fa")


@contextmanager
def process(*command):
    child = subprocess.Popen(command)
    try:
        yield child
    finally:
        if child.poll() is None:
            child.send_signal(signal.SIGINT)
            try:
                child.wait(timeout=8)
            except subprocess.TimeoutExpired:
                child.kill()
                child.wait()


@contextmanager
def isolated_master():
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        port = sock.getsockname()[1]
    uri = f"http://127.0.0.1:{port}"
    os.environ.pop("ROS_HOSTNAME", None)
    os.environ.update(ROS_IP="127.0.0.1", ROS_MASTER_URI=uri, ROS_NAMESPACE="/")
    with process("roscore", "-p", str(port)) as core:
        deadline = time.monotonic() + 15
        while time.monotonic() < deadline and core.poll() is None:
            try:
                with xmlrpc.client.ServerProxy(uri) as master:
                    if master.getPid("/crsf_test")[0] == 1:
                        break
            except OSError:
                pass
            time.sleep(0.1)
        else:
            raise RuntimeError("Private roscore did not start")
        yield


@contextmanager
def virtual_uart(path):
    master_fd, slave_fd = pty.openpty()
    with os.fdopen(master_fd, "wb", buffering=0) as master:
        try:
            tty.setraw(slave_fd)
            os.symlink(os.ttyname(slave_fd), path)
            yield master
        finally:
            os.close(slave_fd)


def sbus_frame(channels, flags=0):
    """Pack CH16..CH1 as a 176-bit word, then send the low byte first."""
    bits = "".join(f"{value:011b}" for value in reversed(channels))
    return b"\x0f" + int(bits, 2).to_bytes(22, "little") + bytes((flags, 0))


def run_sbus(check):
    middle = (992,) * 16
    low = middle[:9] + (326,) + middle[10:]
    high = middle[:9] + (1659,) + middle[10:]
    # Channels 1 and 5 exceed the calibrated range. Channels 3 and 7 are
    # deliberately off center, but still inside the D4WD dead zone.
    moving = (2047, 1659, 1008, 1659, 0, 326, 977, 992, 992, 1659) + (992,) * 5 + (326,)
    axes = (1, 1, 0, 1, -1, -1, 0, 0, 0, 1) + (0,) * 5 + (-1,)

    def drive(disarmed=middle):
        check("CH10 reset", sbus_frame(disarmed), True, False, raw=disarmed)
        check("CH10 high at neutral", sbus_frame(high), True, True, raw=high)
        check("omnidirectional drive", sbus_frame(moving), True, True,
              (0.5, 0.5, 0, 0, 0, 1.0), raw=moving, axes=axes,
              mapped=tuple(v * 2000 for v in axes), flags=0)

    check("CH10 high at startup", sbus_frame(high), True, False, raw=high)
    drive(low)
    check("CH1 only", sbus_frame((326,) + high[1:]), True, True, (0, -0.5, 0, 0, 0, 0))
    check("CH2 only", sbus_frame((992, 326) + high[2:]), True, True, (-0.5, 0, 0, 0, 0, 0))
    for flag in (0x04, 0x08):
        drive()
        check(f"status 0x{flag:02x}", sbus_frame(moving, flag), False, False,
              flags=flag, timeout=1)
        check("recovery requires rearming", sbus_frame(moving), True, False, flags=0)
    drive()
    check("serial silence", b"", False, False, timeout=1)
    check("no restart after silence", sbus_frame(moving), True, False, flags=0)
    drive()
    check("CH10 low stops motion", sbus_frame(low), True, False, raw=low)


def check_manual_graph():
    """Ensure the two nodes use Joy and only the converter publishes velocity."""
    import rospy

    code, message, state = rospy.get_master().getSystemState()
    if code != 1:
        raise RuntimeError(message)
    publishers, subscribers = dict(state[0]), dict(state[1])
    for topic in ("/cmd_vel", "/cmd_vel_rc"):
        if publishers.get(topic):
            raise AssertionError(f"unexpected publishers on {topic}: {publishers[topic]}")
    receiver = publishers.get("/sbus/joy", [])
    converter = publishers.get("/cmd_vel_manual", [])
    if (len(receiver) != 1 or len(converter) != 1 or receiver == converter
            or converter[0] not in subscribers.get("/sbus/joy", [])
            or dict(rospy.get_published_topics()).get("/sbus/joy") != "sensor_msgs/Joy"):
        raise AssertionError(f"expected SBUS -> Joy -> manual velocity, got {state[:2]}")
    print("PASS manual: separate receiver and converter, no direct cmd_vel", flush=True)


def run_manual(check, replug):
    # Test the on-air channel assignment independently of the installed YAML.
    throttle_ch, steering_ch, mode_ch, speed_ch = 3, 1, 10, 9
    stop, manual, auto = 0, 1, 2
    levels = (326, 992, 1659)

    def send(label, switch, *, enabled=False, forward=0, left=0, fast=False,
             flags=0, locked=False, timeout=3):
        raw = [992] * 16
        raw[throttle_ch - 1] = levels[1 + forward]
        raw[steering_ch - 1] = levels[1 - left]
        raw[mode_ch - 1] = levels[switch]
        raw[speed_ch - 1] = levels[2 if fast else 0]
        speed, yaw = (0.5, 1.0) if fast else (0.25, 0.5)
        velocity = (forward * speed, 0, 0, 0, 0, left * yaw) if enabled else (0.0,) * 6
        check(label, sbus_frame(raw, flags), not flags, enabled, velocity,
              mode=stop if locked or flags else switch, high_speed=fast and not flags,
              raw=tuple(raw), timeout=timeout)

    def drive():
        send("neutral stop", stop)
        send("enter manual at neutral", manual, enabled=True)
        send("slow forward", manual, enabled=True, forward=1)

    send("startup lockout", auto, locked=True)
    check_manual_graph()
    drive()
    send("slow reverse", manual, enabled=True, forward=-1)
    send("slow left", manual, enabled=True, left=1)
    send("slow right", manual, enabled=True, left=-1)
    send("fast forward left", manual, enabled=True, forward=1, left=1, fast=True)
    send("fast reverse right", manual, enabled=True, forward=-1, left=-1, fast=True)
    send("stop while moving", stop, forward=-1, left=-1)
    send("stop must be centered", manual, locked=True)
    drive()
    send("switch to auto while moving", auto, forward=1)
    send("auto ignores sticks", auto, forward=-1, left=1)
    send("manual waits for neutral", manual, forward=-1, left=1)
    send("recenter after auto", manual, enabled=True)
    send("drive after auto", manual, enabled=True, forward=1)
    for flag in (0x04, 0x08):
        send(f"flag 0x{flag:02x} stops motion", manual, forward=1, fast=True, flags=flag)
        send("manual locked on recovery", manual, locked=True)
        send("auto locked on recovery", auto, locked=True)
        drive()
    check("serial silence", b"", False, False, mode=stop, high_speed=False, timeout=1)
    send("no restart after silence", manual, forward=1, locked=True)
    drive()
    with replug():
        send("auto locked after serial reconnect", auto, locked=True, timeout=5)
        drive()
        send("final stop", stop)


def run_test(protocol, master, slave_name):
    import rospy
    from geometry_msgs.msg import Twist
    from std_msgs.msg import Bool, Float32MultiArray, Int16MultiArray, UInt8, UInt16MultiArray

    latest = {}

    def receive(msg, name):
        if name == "velocity":
            value = (msg.linear.x, msg.linear.y, msg.linear.z,
                     msg.angular.x, msg.angular.y, msg.angular.z)
        elif name in ("raw", "axes", "mapped"):
            value = tuple(msg.data)
        else:
            value = msg.data
        latest[name] = value

    if protocol == "manual":
        # Check the default joint launch wiring on our isolated master.
        launch_args = []
        topics = (
            ("/cmd_vel_manual", Twist, "velocity"),
            ("/rc/mode", UInt8, "mode"),
            ("/rc/high_speed", Bool, "high_speed"),
            ("/rc/manual_enabled", Bool, "enabled"),
            ("/sbus/connected", Bool, "connected"),
            ("/sbus/channels_raw", UInt16MultiArray, "raw"),
        )
    else:
        launch_args = ["cmd_vel_topic:=/crsf_test/velocity"]
        topics = (
            ("/crsf_test/velocity", Twist, "velocity"),
            (f"/{protocol}/connected", Bool, "connected"),
            (f"/{protocol}/enabled", Bool, "enabled"),
            (f"/{protocol}/channels_raw", UInt16MultiArray, "raw"),
            (f"/{protocol}/channels", Float32MultiArray, "axes"),
        )
    if protocol == "sbus":
        topics += (("/sbus/channels_mapped", Int16MultiArray, "mapped"),
                   ("/sbus/flags", UInt8, "flags"))
    subscriptions = [rospy.Subscriber(topic, kind, receive, key, queue_size=1)
                     for topic, kind, key in topics]
    stopped = (0.0,) * 6

    def check(label, stream, connected, enabled, velocity=stopped, timeout=3, **fields):
        label = f"{protocol}: {label}"
        expected = dict(connected=connected, enabled=enabled, velocity=velocity, **fields)
        latest.clear()
        deadline = time.monotonic() + timeout
        # Allow the Joy -> Twist callback to run even if the previous command
        # happened to match the expected one when the new raw frame arrived.
        required = 3 if protocol == "manual" else 1
        matches = 0
        while time.monotonic() < deadline:
            if driver.poll() is not None:
                raise RuntimeError(f"roslaunch exited during {label}")
            if stream:
                master.write(stream)
            time.sleep(0.02)
            if all(latest.get(k) == v for k, v in expected.items()):
                matches += 1
                if matches == required:
                    print(f"PASS {label}", flush=True)
                    return
                latest.clear()
            elif all(k in latest for k in expected):
                matches = 0
        raise AssertionError(f"{label}: expected {expected}, got {latest}")

    @contextmanager
    def replug():
        nonlocal master
        master.close()  # Kernel hangup while moving, followed by a new tty.
        os.unlink(slave_name)
        check("serial unplug", b"", False, False, timeout=1, **startup)
        with virtual_uart(slave_name) as master:
            yield

    def drive():
        check("neutral, switch low", LINK + LOW, True, False, raw=(992,) * 4 + (172,) + (992,) * 11)
        check("neutral, switch high", LINK + HIGH, True, True)
        check("drive and steer", LINK + MOVE, True, True, (0.5, 0, 0, 0, 0, 1.0),
              raw=(172, 1811, 992, 992, 1811) + (992,) * 11,
              axes=(-1, 1, 0, 0, 1) + (0,) * 11)

    try:
        with process("roslaunch", "--wait", "crsf_ros", f"{protocol}.launch", f"port:={slave_name}",
                     *launch_args) as driver:
            startup = dict(mode=0, high_speed=False) if protocol == "manual" else {}
            check("startup", b"", False, False, timeout=15, **startup)
            if protocol == "manual":
                run_manual(check, replug)
                return
            if protocol == "sbus":
                run_sbus(check)
                return
            check("switch high at startup", LINK + MOVE, True, False)
            drive()
            check("zero uplink quality with ongoing RC", LOST + MOVE, False, False, timeout=1)
            check("recovery requires rearming", LINK + MOVE, True, False)
            drive()
            check("serial silence", b"", False, False, timeout=1.5)
            drive()
            bad_crc = MOVE[:-1] + bytes([MOVE[-1] ^ 1])
            check("corrupt RC with valid telemetry", LINK + bad_crc, False, False, timeout=1.5)
            drive()
            with replug():
                check("reopen with switch high", LINK + MOVE, True, False, timeout=5)
                drive()
    finally:
        for sub in subscriptions:
            sub.unregister()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    suites = ("crsf", "sbus", "manual")
    parser.add_argument("protocol", nargs="?", choices=suites + ("both", "all"), default="all")
    choice = parser.parse_args().protocol
    selected = {"both": suites[:2], "all": suites}.get(choice, (choice,))
    with isolated_master(), tempfile.TemporaryDirectory() as directory:
        import rospy

        rospy.init_node("crsf_test")
        try:
            for name in selected:
                # Fresh PTY for each protocol. Linux PTYs transport bytes but do
                # not emulate the SBUS line inversion or parity errors.
                device = os.path.join(directory, name)
                with virtual_uart(device) as uart:
                    run_test(name, uart, device)
        finally:
            rospy.signal_shutdown("test finished")
