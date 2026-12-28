# Copyright 2026 Thornbots
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
"""PTY integration for the read thread: false heads, same-read stamps and a lost port."""

import os
import pty
import signal
import statistics
import struct
import subprocess
import sys
import tempfile
import time
import tty

from dji_serial_bridge.msg import RefSysStatus, RobotPose
from geometry_msgs.msg import PointStamped
import rclpy
from rclpy.qos import qos_profile_sensor_data

BYTE_NS = 10 * 1000000000 // 115200


def crc(data, polynomial, value):
    for byte in data:
        value ^= byte
        for _ in range(8):
            value = (value >> 1) ^ (polynomial if value & 1 else 0)
    return value


def header(kind, length):
    head = struct.pack('<BHB', 0xa5, length, 0)
    return head + bytes([crc(head, 0x8c, 0xff)]) + struct.pack('<H', kind)


def frame(kind, payload):
    body = header(kind, len(payload)) + payload
    return body + struct.pack('<H', crc(body, 0x8408, 0xffff))


REF = frame(3, struct.pack('<BHHBfB', 1, 100, 200, 3, 0.0, 0))
POSE = frame(2, struct.pack('<6fB', 1.0, 2.0, 0.0, 0.0, 0.0, 0.0, 0))


def stamp_ns(message):
    return message.header.stamp.sec * 1000000000 + message.header.stamp.nanosec


def open_port(link):
    """Put a new pty behind the device link; return its master and slave."""
    master, slave = pty.openpty()
    os.set_blocking(master, False)
    tty.setraw(slave)  # no echo into the wire before the bridge configures it
    os.symlink(os.ttyname(slave), link + '.new')
    os.replace(link + '.new', link)
    return master, slave


rclpy.init()
node = rclpy.create_node('read_recovery_test')
refs, poses = [], []
node.create_subscription(
    RefSysStatus, '/dji_serial_bridge/ref_sys', refs.append, qos_profile_sensor_data)
node.create_subscription(
    RobotPose, '/dji_serial_bridge/pose', poses.append, qos_profile_sensor_data)
goals = node.create_publisher(PointStamped, '/dji_serial_bridge/nav_goal', 10)

with tempfile.TemporaryDirectory() as directory:
    device = os.path.join(directory, 'mcb')
    log_path = os.path.join(directory, 'log')
    master, slave = open_port(device)
    with open(log_path, 'w') as output:
        process = subprocess.Popen(
            [sys.argv[1], '--ros-args', '-p', f'device:={device}', '-p', 'diag_interval_s:=0'],
            stdout=output, stderr=subprocess.STDOUT)

    def log():
        with open(log_path) as text:
            return text.read()

    def spin_until(predicate, what, seconds=5, data=b''):
        deadline = time.monotonic() + seconds
        while not predicate():
            assert process.poll() is None, 'bridge exited\n' + log()
            assert time.monotonic() < deadline, f'{what}\n{log()}'
            if data:
                os.write(master, data)
            rclpy.spin_once(node, timeout_sec=0.02)

    def drain():
        end = time.monotonic() + 0.3
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.02)
        refs.clear()
        poses.clear()

    try:
        spin_until(lambda: refs and goals.get_subscription_count(), 'no first frame', 15, REF)
        drain()

        # A 65535-byte header with a valid CRC8 must not hold back the frames behind it.
        for kind in (2, 3, 99):
            refs.clear()
            os.write(master, header(kind, 0xffff) + REF * 5)
            spin_until(lambda: len(refs) == 5, f'false head of type {kind} blocked reading')
        print('PASS false head: the 5 frames behind it were published')

        # One write() is one read() here, bar scheduling: the pose ended a REF_SYS earlier.
        gaps = []
        for _ in range(9):
            refs.clear()
            poses.clear()
            os.write(master, POSE + REF)
            spin_until(lambda: refs and poses, 'pose and ref_sys missing')
            gaps.append(stamp_ns(refs[0]) - stamp_ns(poses[0]))
        apart = statistics.median(gaps)
        assert apart == len(POSE) * BYTE_NS, (apart, len(POSE) * BYTE_NS)
        print(f'PASS same read: send starts {apart / 1e6:.3f} ms apart')

        # Unplug and replug: both directions return without a restart.
        os.close(master)
        os.close(slave)
        spin_until(lambda: 'disconnected?' in log(), 'hangup not seen')
        master, slave = open_port(device)
        refs.clear()
        spin_until(lambda: refs, 'no frames after the port returned', 10, REF)
        goals.publish(PointStamped())
        wire = b''
        deadline = time.monotonic() + 5
        while len(wire) < 17 and time.monotonic() < deadline:
            try:
                wire += os.read(master, 4096)
            except BlockingIOError:
                time.sleep(0.01)
        assert wire[:1] == b'\xa5' and wire[5:7] == b'\0\0', wire
        print('PASS lost port: reading and writing resumed')
    finally:
        process.send_signal(signal.SIGINT)
        process.wait(timeout=5)
        os.close(master)
        os.close(slave)
        node.destroy_node()
        rclpy.shutdown()
