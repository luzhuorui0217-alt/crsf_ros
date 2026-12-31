#!/usr/bin/env python3
"""ROS Noetic PTY tests. Run both by default or pass 'crsf' or 'sbus'."""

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

    # Also remap the motion command away from the robot's normal topic.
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
        while time.monotonic() < deadline:
            if driver.poll() is not None:
                raise RuntimeError(f"roslaunch exited during {label}")
            if stream:
                master.write(stream)
            time.sleep(0.02)
            if all(latest.get(k) == v for k, v in expected.items()):
                print(f"PASS {label}", flush=True)
                return
        raise AssertionError(f"{label}: expected {expected}, got {latest}")

    def drive():
        check("neutral, switch low", LINK + LOW, True, False, raw=(992,) * 4 + (172,) + (992,) * 11)
        check("neutral, switch high", LINK + HIGH, True, True)
        check("drive and steer", LINK + MOVE, True, True, (0.5, 0, 0, 0, 0, 1.0),
              raw=(172, 1811, 992, 992, 1811) + (992,) * 11,
              axes=(-1, 1, 0, 0, 1) + (0,) * 11)

    try:
        with process("roslaunch", "--wait", "crsf_ros", f"{protocol}.launch", f"port:={slave_name}",
                     "cmd_vel_topic:=/crsf_test/velocity") as driver:
            check("startup", b"", False, False, timeout=15)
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
            master.close()  # Kernel hangup while moving, followed by a new tty.
            os.unlink(slave_name)
            check("serial unplug", b"", False, False, timeout=1)
            with virtual_uart(slave_name) as master:
                check("reopen with switch high", LINK + MOVE, True, False, timeout=5)
                drive()
    finally:
        for sub in subscriptions:
            sub.unregister()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("protocol", nargs="?", choices=("crsf", "sbus", "both"), default="both")
    choice = parser.parse_args().protocol
    with isolated_master(), tempfile.TemporaryDirectory() as directory:
        import rospy

        rospy.init_node("crsf_test")
        try:
            for name in (("crsf", "sbus") if choice == "both" else (choice,)):
                # Fresh PTY for each protocol. Linux PTYs transport bytes but do
                # not emulate the SBUS line inversion or parity errors.
                device = os.path.join(directory, name)
                with virtual_uart(device) as uart:
                    run_test(name, uart, device)
        finally:
            rospy.signal_shutdown("test finished")
