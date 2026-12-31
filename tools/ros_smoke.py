#!/usr/bin/env python3
"""Linux / ROS Noetic integration test with a private master and a pseudo-UART."""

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


def run_test(master, slave_name):
    import rospy
    from geometry_msgs.msg import Twist
    from std_msgs.msg import Bool, Float32MultiArray, UInt16MultiArray

    rospy.init_node("crsf_test")
    latest = {}

    def receive(msg, name):
        if name == "velocity":
            value = (msg.linear.x, msg.linear.y, msg.linear.z,
                     msg.angular.x, msg.angular.y, msg.angular.z)
        elif name in ("raw", "axes"):
            value = tuple(msg.data)
        else:
            value = msg.data
        latest[name] = value

    # Also remap the motion command away from the robot's normal topic.
    topics = (
        ("/crsf_test/velocity", Twist, "velocity"),
        ("/crsf/connected", Bool, "connected"),
        ("/crsf/enabled", Bool, "enabled"),
        ("/crsf/channels_raw", UInt16MultiArray, "raw"),
        ("/crsf/channels", Float32MultiArray, "axes"),
    )
    subscriptions = [rospy.Subscriber(topic, kind, receive, key, queue_size=1)
                     for topic, kind, key in topics]
    stopped = (0.0,) * 6

    def check(label, stream, connected, enabled, velocity=stopped, timeout=3, **fields):
        expected = dict(connected=connected, enabled=enabled, velocity=velocity, **fields)
        latest.clear()
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if driver.poll() is not None:
                raise RuntimeError(f"crsf_node exited during {label}")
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
        with process("roslaunch", "--wait", "crsf_ros", "crsf.launch", f"port:={slave_name}",
                     "cmd_vel_topic:=/crsf_test/velocity") as driver:
            check("startup", b"", False, False, timeout=15)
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
        rospy.signal_shutdown("test finished")


if __name__ == "__main__":
    with isolated_master(), tempfile.TemporaryDirectory() as directory:
        device = os.path.join(directory, "receiver")
        with virtual_uart(device) as uart:
            run_test(uart, device)
