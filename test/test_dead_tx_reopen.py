# Copyright 2026 Thornbots
#
# This program is free software: you can redistribute it and/or modify
# it under the terms of the GNU General Public License as published by
# the Free Software Foundation, either version 3 of the License, or
# (at your option) any later version.
#
# This program is distributed in the hope that it will be useful,
# but WITHOUT ANY WARRANTY; without even the implied warranty of
# MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
# GNU General Public License for more details.
#
# You should have received a copy of the GNU General Public License
# along with this program.  If not, see <https://www.gnu.org/licenses/>.

import os
import pty
import signal
import struct
import subprocess
import sys
import tempfile
import time

from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import PointStamped
import rclpy

NODE, SHIM = sys.argv[1:3]


def crc(data, polynomial, value):
    for byte in data:
        value ^= byte
        for _ in range(8):
            value = (value >> 1) ^ (polynomial if value & 1 else 0)
    return value


def frame(kind, payload):
    header = struct.pack('<BHB', 0xa5, len(payload), 0)
    header += bytes([crc(header, 0x8c, 0xff)]) + struct.pack('<H', kind)
    body = header + payload
    return body + struct.pack('<H', crc(body, 0x8408, 0xffff))


def nav_goals(data):
    assert len(data) % 17 == 0, f'partial frame on the wire: {len(data)} bytes'
    values = []
    for i in range(0, len(data), 17):
        one = data[i:i + 17]
        assert one[0] == 0xa5 and struct.unpack('<H', one[5:7])[0] == 0, one
        assert crc(one[:15], 0x8408, 0xffff) == struct.unpack('<H', one[15:])[0], one
        values.append(int(struct.unpack('<f', one[7:11])[0]))
    return values


def run_case(node, seconds, read_wire=True, **fake):
    status = {}

    def receive(message):
        for item in message.status:
            if item.name.endswith('Serial link') and item.values:
                status.update({v.key: int(v.value) for v in item.values})
                status.setdefault('messages', set()).add(item.message)

    subscription = node.create_subscription(DiagnosticArray, '/diagnostics', receive, 10)
    goals = node.create_publisher(PointStamped, '/dji_serial_bridge/nav_goal', 10)
    master, slave = pty.openpty()
    os.set_blocking(master, False)
    device = os.ttyname(slave)
    env = dict(os.environ, LD_PRELOAD=SHIM, FAKE_UART_DEVICE=device,
               **{f'FAKE_UART_{k}': str(v) for k, v in fake.items()})
    ref = frame(3, struct.pack('<BHHBfB', 1, 100, 200, 3, 0.0, 0))
    wire = b''
    sent = 0
    with tempfile.TemporaryFile(mode='w+') as output:
        process = subprocess.Popen(
            [NODE, '--ros-args', '-p', f'device:={device}', '-p', 'diag_interval_s:=0',
             '-p', 'diagnostic_updater.period:=0.1'],
            env=env, stdout=output, stderr=subprocess.STDOUT)
        try:
            deadline = time.monotonic() + 10
            while goals.get_subscription_count() == 0 or not status:
                rclpy.spin_once(node, timeout_sec=0.02)
                assert time.monotonic() < deadline, 'bridge not discovered'
            end = time.monotonic() + seconds
            settle = end + 0.5
            while time.monotonic() < settle:
                assert process.poll() is None, 'bridge exited'
                os.write(master, ref)
                if time.monotonic() < end:
                    message = PointStamped()
                    message.point.x = float(sent)
                    goals.publish(message)
                    sent += 1
                if read_wire:
                    try:
                        wire += os.read(master, 65536)
                    except BlockingIOError:
                        pass
                rclpy.spin_once(node, timeout_sec=0)
                time.sleep(0.02)
        finally:
            process.send_signal(signal.SIGINT)
            process.wait(timeout=5)
            os.close(master)
            os.close(slave)
            node.destroy_subscription(subscription)
            node.destroy_publisher(goals)
        output.seek(0)
        return sent, wire, status, output.read()


rclpy.init()
test_node = rclpy.create_node('dead_tx_test')
try:
    sent, wire, status, log = run_case(test_node, 5, DEAD_OPENS=2)
    values = nav_goals(wire)
    assert values, f'no goal of {sent} reached the wire'
    assert status['tx_reopens'] == 2, (status, log)
    assert log.count('UART TX dead on') == 2, log
    assert 'draining bytes again' in log, log
    assert 'close would block' not in log, log
    assert 'UART TX not draining' in status['messages'], status
    assert values[-1] == sent - 1, (values, sent)
    assert values == list(range(values[0], sent)), values
    assert status['ref_sys_msgs_pub'] > 150, status
    assert status['crc8_errors'] + status['crc16_errors'] == 0, status
    print(f'PASS dead TX: 2 reopens, then goals {values[0]}..{values[-1]} arrived whole')

    sent, _, status, log = run_case(test_node, 3, read_wire=False)
    assert status['tx_reopens'] == 0 and 'UART TX dead' not in log, (status, log)
    assert status['nav_goal_msgs_tx'] == sent, (status, sent)
    print('PASS absent MCB: no reopen')

    sent, wire, status, log = run_case(test_node, 3, EAGAIN_AT=20)
    assert status['tx_reopens'] == 0 and status['tx_short_writes'] == 1, (status, log)
    assert nav_goals(wire) == [n for n in range(sent) if n != 19], (sent, nav_goals(wire))
    print('PASS transient EAGAIN: one frame lost, no reopen')
finally:
    test_node.destroy_node()
    rclpy.shutdown()
