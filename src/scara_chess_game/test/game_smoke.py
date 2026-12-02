#!/usr/bin/env python3
"""Run after sourcing the built ROS workspace: python3 test/game_smoke.py."""
from collections import deque
from contextlib import ExitStack
import math
import os
from pathlib import Path
import struct
import subprocess
import tempfile
import time
import uuid

from ament_index_python.packages import get_package_prefix, get_package_share_directory
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
import yaml

from scara_chess_interfaces.msg import (
    EngineRequest, EngineResult, Observation, PcbMessage, ReviewRequest, VisionRequest,
)

CONNECT, BOARD_LOCKED, USER_TURN, ILLEGAL, BAD_SETUP, MOVE, _, FAULT, METRICS = range(1, 10)
SETUP, END_TURN, DONE = range(1, 4)
NEW_GAME_BUTTON, NEW_GAME = 5, 10
START = 'rnbqkbnr/pppppppp/8/8/8/8/PPPPPPPP/RNBQKBNR'
E4 = 'rnbqkbnr/pppppppp/8/8/4P3/8/PPPP1PPP/RNBQKBNR'
ELO = 1550


def require(condition, message):
    if not condition:
        raise AssertionError(message)


def stop_node(proc):
    if proc.poll() is None:
        proc.terminate()
    try:
        proc.wait(timeout=5)
    except subprocess.TimeoutExpired:
        proc.kill()
        proc.wait()


class Probe:
    def __init__(self, node):
        self.node = node
        self.topics = {}
        self.subscriptions = []
        self.ack = node.create_publisher(PcbMessage, 'chess/pcb/ack', 10)
        self.event = node.create_publisher(PcbMessage, 'chess/pcb/event', 10)
        self.vision = node.create_publisher(Observation, 'chess/vision/result', 10)
        self.observe(PcbMessage, 'chess/pcb/command')
        self.observe(VisionRequest, 'chess/vision/request')
        self.observe(ReviewRequest, 'chess/vision/review')
        self.observe(EngineRequest, 'chess/engine/request')
        self.observe(EngineResult, 'chess/engine/result')
        self.observe(Observation, 'chess/before',
                     QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.event_id = 0

    def observe(self, kind, topic, qos=10):
        queue = self.topics[topic] = deque()
        self.subscriptions.append(self.node.create_subscription(kind, topic, queue.append, qos))

    def take(self, topic):
        queue = self.topics[topic]
        deadline = time.monotonic() + 15
        while not queue:
            if time.monotonic() >= deadline:
                raise AssertionError(f'Timed out waiting for {topic}')
            rclpy.spin_once(self.node, timeout_sec=0.1)
        return queue.popleft()

    def quiet(self, *topics):
        deadline = time.monotonic() + 0.15
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.02)
        for topic in topics:
            require(not self.topics[topic], f'Unexpected early message on {topic}')

    def command(self, code, *, acknowledge=True):
        m = self.take('chess/pcb/command')
        require(m.opcode == code, f'Expected PCB command {code}, received {m}')
        if acknowledge:
            self.accept(m)
        return m

    def accept(self, m):
        self.ack.publish(PcbMessage(seq=m.seq, opcode=m.opcode, data=[0]))

    def button(self, opcode, payload=b''):
        self.event_id += 1
        self.event.publish(PcbMessage(seq=self.event_id, opcode=opcode, data=list(payload)))

    def capture(self, board, *, lock=False):
        request = self.take('chess/vision/request')
        require(request.lock == lock, f'Unexpected vision request {request}')
        self.vision.publish(Observation(id=request.id, placement=board))
        return request.id

    def metrics(self, fullmove):
        # No opening reply after e2e4 is a capture.
        m = self.command(METRICS)
        require(bytes(m.data) == bytes(10) + struct.pack('<H', fullmove), f'Incorrect metrics {m}')


def scenario(config, config_path, mismatched_final):
    # Every test publisher and all three real nodes share a unique namespace.
    # This process never opens a camera or CAN socket.
    namespace = '/scara_smoke_' + uuid.uuid4().hex
    with ExitStack() as stack:
        node = rclpy.create_node('simulated_pcb_and_camera', namespace=namespace)
        stack.callback(node.destroy_node)
        probe = Probe(node)
        for package, name, params in (
            ('scara_chess_rules', 'illegal_move_node', []),
            ('scara_chess_rules', 'stockfish_node', ['-p', 'movetime_ms:=100']),
            ('scara_chess_game', 'orchestrator_node', ['-p', f'arm_config:={config_path}']),
        ):
            exe = Path(get_package_prefix(package)) / 'lib' / package / name
            process = subprocess.Popen([str(exe), '--ros-args', '-r', f'__ns:={namespace}', *params])
            stack.callback(stop_node, process)

        connect = probe.command(CONNECT, acknowledge=False)
        probe.ack.publish(PcbMessage(seq=(connect.seq + 1) % 65536, opcode=CONNECT, data=[0]))
        probe.quiet('chess/vision/request')
        probe.accept(connect)
        initial_lock = probe.take('chess/vision/request')
        require(initial_lock.lock, 'Expected empty-board lock')
        probe.vision.publish(Observation(id=initial_lock.id, retryable_lock=True,
                                         error='Show the empty board and all 49 inner corners'))
        probe.quiet('chess/pcb/command', 'chess/vision/request')
        retry_id = probe.capture('', lock=True)
        require(retry_id != initial_lock.id, 'Lock retry reused the failed frame ID')
        probe.command(BOARD_LOCKED)
        probe.button(SETUP, struct.pack('<H', ELO))
        setup_id = probe.capture(E4)  # Legal position, but not the starting arrangement.
        probe.command(BAD_SETUP)
        review = probe.take('chess/vision/review')
        require((review.id, review.reason, review.expected_placement) ==
                (setup_id, 'incorrect_setup', START), 'Wrong setup review')
        probe.button(SETUP, struct.pack('<H', ELO))
        probe.capture(START)
        probe.metrics(1)
        probe.command(USER_TURN)

        probe.button(END_TURN)
        rejected_id = probe.capture(START)
        probe.command(ILLEGAL)
        review = probe.take('chess/vision/review')
        require((review.id, review.reason, review.expected_placement) ==
                (rejected_id, 'unmatched_white_move', ''), 'Wrong White move review')
        baseline = probe.take('chess/before')
        require((baseline.id, baseline.placement) == (rejected_id, START), 'Incorrect initial baseline')
        probe.button(END_TURN)
        accepted_id = probe.capture(E4)
        probe.metrics(1)
        baseline = probe.take('chess/before')
        require((baseline.id, baseline.placement) == (accepted_id, START), 'Illegal retry changed baseline')
        engine_request = probe.take('chess/engine/request')
        require(list(engine_request.history) == ['e2e4'] and engine_request.elo == ELO,
                f'Wrong engine input {engine_request}')
        engine = probe.take('chess/engine/result')
        require(not engine.error and engine.uci and engine.id == engine_request.id, str(engine))

        move = probe.command(MOVE, acknowledge=False)
        require(len(move.data) == 28, f'Unexpected motion payload {move}')
        origin, dest = engine.uci[:2], engine.uci[2:4]
        from_j, to_j = config['squares'][origin], config['squares'][dest]
        rotation = 360 * ((to_j[0] - from_j[0]) + (to_j[1] - from_j[1]))
        expected = [*from_j, 100, *to_j, 100, rotation]
        actual = struct.unpack('<7f', bytes(move.data))
        require(all(math.isclose(x, y, abs_tol=0.0001) for x, y in zip(actual, expected)),
                f'Wrong physical plan for {engine.uci}: {actual}')
        # Exercise the two distinct delivery paths. A completed movement must
        # match the command sequence and acceptance ACK before camera verification.
        probe.button(DONE, struct.pack('<H', (move.seq + 1) % 65536))
        probe.button(DONE, struct.pack('<H', move.seq))
        probe.quiet('chess/vision/request', 'chess/pcb/command')
        probe.accept(move)
        final_placement = engine.fen.split()[0]
        verify_id = probe.capture(E4 if mismatched_final else final_placement)
        if mismatched_final:
            for board in (E4, final_placement):
                fault = probe.command(FAULT)
                require(bytes(fault.data) == bytes([10]), 'Wrong board-verification fault')
                review = probe.take('chess/vision/review')
                require((review.id, review.reason, review.expected_placement) ==
                        (verify_id, 'position_mismatch', final_placement), 'Wrong Black move review')
                probe.quiet('chess/pcb/command', 'chess/vision/request', 'chess/engine/request')
                probe.button(END_TURN)
                verify_id = probe.capture(board)
        probe.metrics(2)
        probe.command(USER_TURN)
        probe.button(END_TURN)
        next_id = probe.capture(final_placement)
        probe.command(ILLEGAL)  # No white move this time.
        next_baseline = probe.take('chess/before')
        require((next_baseline.id, next_baseline.placement) == (next_id, final_placement),
                'Black move was not committed as the next white baseline')
        probe.button(NEW_GAME_BUTTON)
        probe.command(NEW_GAME)
        probe.quiet('chess/vision/request', 'chess/pcb/command')
        probe.button(SETUP, struct.pack('<H', ELO))
        probe.capture(final_placement)
        probe.command(BAD_SETUP)
        probe.button(SETUP, struct.pack('<H', ELO))
        probe.capture(START)
        probe.metrics(1)
        probe.command(USER_TURN)
        print(f'White e2e4, Stockfish {engine.uci}, camera verification '
              f'{"passed after button retry" if mismatched_final else "passed"}', flush=True)


def main():
    os.environ['ROS_LOCALHOST_ONLY'] = '1'
    os.environ['ROS_DOMAIN_ID'] = '197'
    rclpy.init()
    try:
        source = Path(get_package_share_directory('scara_chess_game')) / 'config/arm.yaml'
        config = yaml.safe_load(source.read_text())
        config['depth_mm'] = dict.fromkeys('pnbrqk', 100)
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / 'arm.yaml'
            path.write_text(yaml.safe_dump(config))
            for mismatch in (False, True):
                scenario(config, path, mismatch)
    finally:
        rclpy.shutdown()


if __name__ == '__main__':
    main()
