#!/usr/bin/env python3
"""After sourcing the ROS install, run this file to test the bridge in a private vcan namespace."""

import os
from pathlib import Path
import signal
import socket
import struct
import subprocess
import sys
import time

import rclpy
from scara_chess_interfaces.msg import PcbMessage

COMMAND, COMMAND_ACK, EVENT, EVENT_ACK = range(0x350, 0x354)
FRAME = struct.Struct("=IBBBB64s")
VIRTUAL_BUS = "chess_vcan"


def send(bus, can_id, opcode, seq, body=b""):
    data = struct.pack("<BBH", 2, opcode, seq) + body
    bus.send(FRAME.pack(can_id, len(data), 1, 0, 0, data))


def read_frame(bus):
    try:
        frame = bus.recv(FRAME.size)
    except TimeoutError:
        return None
    assert len(frame) == FRAME.size
    can_id, size, flags, _, _, data = FRAME.unpack(frame)
    assert flags & 1
    return can_id, data[:size]


def check_bridge(bus, node):
    pub = node.create_publisher(PcbMessage, "chess/pcb/command", 10)
    acks, events = [], []
    node.create_subscription(PcbMessage, "chess/pcb/ack", acks.append, 10)
    node.create_subscription(PcbMessage, "chess/pcb/event", events.append, 10)

    def until(condition, timeout=3):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            value = condition()
            if value:
                return value
            rclpy.spin_once(node, timeout_sec=0.02)
        raise AssertionError("Timed out waiting for a bridge response")

    def issue(opcode, seq, data=b""):
        pub.publish(PcbMessage(opcode=opcode, seq=seq, data=list(data)))

    def receive():
        return until(lambda: read_frame(bus))

    until(lambda: pub.get_subscription_count() and node.count_publishers("chess/pcb/event")
          and node.count_publishers("chess/pcb/ack"), timeout=10)
    issue(1, 11)
    assert receive() == (COMMAND, bytes([2, 1, 11, 0]))
    send(bus, COMMAND_ACK, 6, 11, bytes([0]))  # wrong opcode
    send(bus, COMMAND_ACK, 1, 12, bytes([0]))  # wrong sequence
    send(bus, COMMAND_ACK, 1, 11, bytes([0]))
    until(lambda: acks)
    assert [(a.opcode, a.seq, list(a.data)) for a in acks] == [(1, 11, [0])]

    for n, size in ((28, 32), (56, 64)):
        body = bytes(range(n))
        issue(6, n, body)
        expected = struct.pack("<BBH", 2, 6, n) + body
        assert receive() == (COMMAND, expected.ljust(size, bytes(1)))
        send(bus, COMMAND_ACK, 6, n, bytes([1]))
        until(lambda: any(a.seq == n and list(a.data) == [1] for a in acks))

    for _ in range(2):
        send(bus, EVENT, 3, 17, struct.pack("<H", 56))
        assert receive() == (EVENT_ACK, bytes([2, 3, 17, 0, 0]))
    until(lambda: events)
    send(bus, EVENT, 4, 66)  # malformed FAULT
    assert receive() == (EVENT_ACK, bytes([2, 4, 66, 0, 2]))

    # The STM32 restarts event numbering at a new CONNECT. Queue two messages
    # ahead of its ACK to check early faults and the reused sequence together.
    issue(1, 70)
    assert receive() == (COMMAND, bytes([2, 1, 70, 0]))
    send(bus, EVENT, 4, 16, bytes([3]))
    send(bus, EVENT, 3, 17, struct.pack("<H", 56))
    send(bus, COMMAND_ACK, 1, 70, bytes([0]))
    assert receive() == (EVENT_ACK, bytes([2, 4, 16, 0, 0]))
    assert receive() == (EVENT_ACK, bytes([2, 3, 17, 0, 0]))
    until(lambda: len(events) >= 3)
    assert [(e.opcode, e.seq, list(e.data)) for e in events] == [
        (3, 17, [56, 0]), (4, 16, [3]), (3, 17, [56, 0])]

    start = time.monotonic()
    issue(6, 800, bytes(range(28)))
    assert receive()[0] == COMMAND
    until(lambda: any(a.seq == 800 and list(a.data) == [255] for a in acks), timeout=3.5)
    assert time.monotonic() - start >= 1.9
    assert read_frame(bus) is None  # no automatic replay after missing motion ACK


def main():
    if len(sys.argv) == 1:
        # A fresh namespace has no route to the Jetson's physical CAN interface.
        command = ('ip link set lo up && ip link add chess_vcan type vcan && '
                   'ip link set chess_vcan up && exec "$@"')
        subprocess.run(["unshare", "--user", "--map-root-user", "--net", "sh", "-ec",
                        command, "sh", sys.executable, str(Path(__file__).resolve()), "--inside"],
                       check=True, env={**os.environ, "ROS_DOMAIN_ID": "179", "ROS_LOCALHOST_ONLY": "1"})
        return
    assert sys.argv[1:] == ["--inside"]
    assert {name for _, name in socket.if_nameindex()} == {"lo", VIRTUAL_BUS}
    with socket.socket(socket.PF_CAN, socket.SOCK_RAW, socket.CAN_RAW) as bus:
        bus.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FD_FRAMES, 1)
        bus.bind((VIRTUAL_BUS,))
        bus.settimeout(0.1)
        rclpy.init()
        node = rclpy.create_node("verify_pcb_bridge")
        bridge = subprocess.Popen(["ros2", "run", "scara_chess_io", "pcb_node", "--ros-args",
                                   "-p", "can_interface:=" + VIRTUAL_BUS], start_new_session=True)
        try:
            check_bridge(bus, node)
        finally:
            os.killpg(bridge.pid, signal.SIGINT)
            bridge.wait(timeout=10)
            node.destroy_node()
            rclpy.shutdown()
    print("Virtual CAN and ROS bridge checks passed.")


if __name__ == "__main__":
    main()
