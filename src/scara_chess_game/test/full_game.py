#!/usr/bin/env python3
"""Play games and verify promotion handling on a private virtual CAN bus."""
import argparse
from contextlib import ExitStack
import os
from pathlib import Path
import shutil
import socket
import struct
import subprocess
import sys
import tempfile
import time

import rclpy
from ament_index_python.packages import get_package_prefix
import yaml
from scara_chess_interfaces.msg import EngineResult, Observation, PcbMessage
from fixtures.special_moves import LINES
from synthetic_camera import create_camera

ROOT = Path(__file__).resolve().parents[3]
FIRMWARE = ROOT / 'mcu_src/chess_game_rbt6'
FILES = 'abcdefgh'
OUTCOMES = {'White wins', 'Black wins', 'Draw'}


def check(condition, message):
    if not condition:
        raise AssertionError(message)


def stop(process):
    if process.poll() is None:
        process.terminate()
    try:
        process.wait(timeout=4)
    except subprocess.TimeoutExpired:
        process.kill()
        process.wait()


class Table:
    """Maintain the pieces on the table from simulated grip and release events."""
    def __init__(self, config):
        self.locations = dict(config['squares'])
        self.contact_depths = config['depth_mm']
        self.spare_queens = len(config['promotion_reserves']['q'])
        self.pieces = {}
        for rank, pieces in ((1, 'RNBQKBNR'), (2, 'P'*8), (7, 'p'*8), (8, 'rnbqkbnr')):
            self.pieces.update({f'{file}{rank}': p for file, p in zip(FILES, pieces)})
        for i, pose in enumerate(config['drop_slots']):
            self.locations[f'tray{i}'] = pose[:2]
        for kind, poses in config['promotion_reserves'].items():
            for i, pose in enumerate(poses):
                name = f'reserve{kind}{i}'
                self.locations[name] = pose[:2]
                self.pieces[name] = kind
        self.held = None
        self.transfers = 0
        self.records = []

    def magnet(self, edge, j0, j1):
        names = [name for name, (x,y) in self.locations.items()
                 if abs(x-j0) < 1e-5 and abs(y-j1) < 1e-5]
        check(len(names) == 1, f'Unknown or ambiguous magnet location {j0}, {j1}')
        name = names[0]
        if edge == 'PICK':
            check(self.held is None and name in self.pieces, f'Empty pick at {name}')
            self.held = self.pieces.pop(name)
            self.pick = name
        else:
            check(self.held is not None and name not in self.pieces, f'Occupied placement at {name}')
            self.pieces[name] = self.held
            self.records.append((self.pick, name, self.held))
            self.held = None
            self.transfers += 1

    def placement(self, proxy_queens=()):
        check(self.held is None, 'Camera capture while holding a piece')
        for square in proxy_queens:
            check(self.pieces.get(square) == 'p', f'Expected a physical pawn on {square}')
        ranks = []
        for r in range(8, 0, -1):
            row = ''
            empty = 0
            for f in FILES:
                p = self.pieces.get(f'{f}{r}')
                if f'{f}{r}' in proxy_queens:
                    p = 'q'
                if p:
                    row += (str(empty) if empty else '') + p
                    empty = 0
                else:
                    empty += 1
            ranks.append(row + (str(empty) if empty else ''))
        return '/'.join(ranks)

    def white_move(self, move):
        source, target = move[:2], move[2:4]
        piece = self.pieces.pop(source)
        check(piece.isupper(), f'White tried to move {piece} on {source}')
        captured = self.pieces.pop(target, None)
        if piece == 'P' and source[0] != target[0] and captured is None:
            check(self.pieces.pop(target[0] + source[1]) == 'p', 'Invalid en passant capture')
        if piece == 'K' and abs(ord(source[0])-ord(target[0])) == 2:
            rook, destination = ('h1','f1') if target[0]=='g' else ('a1','d1')
            self.pieces[destination] = self.pieces.pop(rook)
        self.pieces[target] = move[4].upper() if len(move)==5 else piece


class WhitePlayer:
    def __init__(self, stack):
        path = (shutil.which('stockfish') or next((p for p in (
            '/usr/games/stockfish', str(Path.home()/'.local/opt/stockfish/usr/games/stockfish'))
            if os.access(p, os.X_OK)), None))
        check(path, 'Stockfish executable required for independent White player')
        self.path = path
        self.proc = subprocess.Popen([path], stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True)
        stack.callback(stop, self.proc)
        self.send('uci')
        self.until('uciok')

    def send(self, command):
        self.proc.stdin.write(command + '\n')
        self.proc.stdin.flush()

    def until(self, prefix):
        for line in self.proc.stdout:
            if line.startswith(prefix):
                return line.strip()
        raise RuntimeError('White Stockfish exited early')

    def position(self, history):
        self.send('position startpos' + (' moves ' + ' '.join(history) if history else ''))

    def in_check(self, history):
        self.position(history)
        self.send('d')
        return bool(self.until('Checkers:').partition(':')[2].strip())

    def choose(self, history):
        self.position(history)
        self.send('go depth 10')
        return self.until('bestmove ').split()[1]


class Game:
    def __init__(self, node, pcb, table, white, scenario):
        self.node, self.pcb, self.table, self.white = node, pcb, table, white
        self.scenario = scenario
        self.line = LINES.get(scenario)
        self.move_sizes = []
        self.wire_transfers = []
        self.metrics = b''
        self.displayed_queen_pawns = []
        self.proxy_queens = set()
        self.spare_queens = table.spare_queens
        if self.line:
            self.commands = node.create_subscription(PcbMessage, 'chess/pcb/command', self.command, 10)
        self.history = []
        self.partial = ''
        self.state = self.info = ''
        self.bad_setup = self.illegal = False
        self.waiting_for_white = False
        self.verified = 0
        self.black_moves = 0
        self.next_verify = None
        self.captures = 0
        self.castles = 0
        self.promotions = 0
        self.terminal_elo = 0
        self.last_progress = time.monotonic()
        os.set_blocking(pcb.stdout.fileno(), False)
        self.vision = node.create_subscription(Observation, 'chess/vision/result', self.observed, 10)
        self.engine = node.create_subscription(EngineResult, 'chess/engine/result', self.engine_result, 10)

    def command(self, command):
        if command.opcode == 6:  # MOVE payload length excludes the CAN header and DLC padding.
            self.move_sizes.append(len(command.data))
            self.wire_transfers.extend(struct.iter_unpack('<7f', bytes(command.data)))
        elif command.opcode == 9:  # Captures are always the first ten METRICS bytes.
            self.metrics = bytes(command.data[:10])

    def verify_specials(self):
        expected = [
            ('g8', 'f6', 'n'), ('g7', 'g6', 'p'), ('f8', 'g7', 'b'),
            ('e8', 'g8', 'k'), ('h8', 'f8', 'r'),  # Black castles.
            ('b7', 'b5', 'p'), ('b5', 'b4', 'p'),
            ('a4', 'tray0', 'P'), ('b4', 'a3', 'p'),  # Black captures en passant.
            ('a3', 'a2', 'p'),
            ('b1', 'tray1', 'N'), ('a2', 'tray2', 'p'), ('reserveq0', 'b1', 'q'),
        ]
        check(self.table.records == expected, f'Wrong magnet transfers: {self.table.records}')
        check(self.move_sizes == [28, 28, 28, 56, 28, 28, 56, 28, 56, 28],
              f'Incorrect single/double MOVE batches: {self.move_sizes}')
        pieces = self.table.pieces
        check([pieces.get(f'tray{i}') for i in range(20)] == ['P', 'N', 'p'] + [None] * 17,
              'Incorrect linear tray inventory')
        check('reserveq0' not in pieces, 'Black queen reserve should be empty')
        check(self.table.placement() == 'rnbq1rk1/p1ppppbp/5np1/8/3P3N/6PP/1PP1PPB1/RqBQ1RK1',
              'Incorrect physical board after queen promotion')
        print('Scripted special moves passed: 9 camera-verified Black replies, 13 magnet transfers, '
              'castling, en passant, capture-promotion in 2 batches, trays P/N/p, White to move.',
              flush=True)

    def verify_proxy(self):
        check(self.table.records[-5:] == [
            ('b1', 'tray1', 'N'), ('a2', 'b1', 'p'),  # ...axb1=Q, physical pawn remains.
            ('b3', 'tray2', 'P'), ('b1', 'b3', 'p'),  # ...Qxb3 moves two ranks up.
            ('d7', 'd5', 'p'),                        # After White c2xb3 captures the queen.
        ], f'Incorrect promoted-pawn transfers: {self.table.records}')
        check(self.table.transfers == len(self.wire_transfers) == 15, 'Unexpected transfers for proxy line')
        for index in (-4, -2):
            pick_depth = self.wire_transfers[index][2]
            place_depth = self.wire_transfers[index][5]
            check(pick_depth == place_depth == self.table.contact_depths['p'],
                  'Pawn-shaped queen requires pawn contact depth at both ends')
        check(self.table.contact_depths['p'] != self.table.contact_depths['q'], 'Depth fixture is ambiguous')
        check(self.table.placement() == 'rnbq1rk1/p1p1ppbp/5np1/3p4/3P3N/1P4PP/4PPB1/R1BQ1RK1',
              'Unexpected final physical board after White captures the promoted queen')
        check(not self.proxy_queens and self.table.spare_queens == 0, 'Incorrect final proxy inventory')
        tray = [self.table.pieces.get(f'tray{i}') for i in range(20)]
        check(tray == ['P', 'N', 'P'] + [None]*17, f'Promoted pawn incorrectly discarded: {tray}')
        check(self.displayed_queen_pawns == [(), ('b1',), ('b3',), ()],
              f'Unexpected queen squares on the display: {self.displayed_queen_pawns}')
        check(self.metrics == bytes([2,1,0,0,0, 0,0,0,0,1]), f'Incorrect capture counts: {self.metrics}')
        print('Pawn-shaped queen passed: capture-promotion on b1 with no spare, Qxb3 at pawn depth, '
              'White c2xb3 captured a logical queen, display cleared and play continued.', flush=True)

    def observed(self, result):
        check(not result.error, f'Synthetic camera error: {result.error}')
        if self.next_verify is not None and result.id > self.engine_id:
            physical = self.table.placement()
            check(result.placement == physical, f'Vision {result.placement}, magnet result {physical}')
            logical = self.table.placement(self.proxy_queens)
            check(logical == self.next_verify, f'Promoted roles give {logical}, engine expects {self.next_verify}')
            self.verified += 1
            self.next_verify = None

    def engine_result(self, result):
        check(not result.error and result.uci, f'Black engine error {result.error}')
        check(len(self.history) % 2 == 1, 'Engine selected two consecutive Black moves')
        self.history.append(result.uci)
        self.black_moves += 1
        self.captures += bool(result.captured_square)
        self.castles += bool(result.rook_from)
        self.promotions += len(result.uci) == 5
        source, target = result.uci[:2], result.uci[2:4]
        if source in self.proxy_queens:
            self.proxy_queens.remove(source)
            self.proxy_queens.add(target)
        elif result.uci[4:] == 'q':
            if self.spare_queens:
                self.spare_queens -= 1
            else:
                self.proxy_queens.add(target)
        self.engine_id = result.id
        self.next_verify = result.fen.split()[0]
        if self.black_moves % 10 == 0:
            print(f'Black move {self.black_moves}: {result.uci}', flush=True)

    def firmware_output(self):
        while True:
            try:
                chunk = os.read(self.pcb.stdout.fileno(), 65536)
            except BlockingIOError:
                break
            if not chunk:
                raise RuntimeError(f'Virtual PCB exited: {self.pcb.poll()}')
            self.partial += chunk.decode()
        lines = self.partial.split('\n')
        self.partial = lines.pop()
        for line in lines:
            self.last_progress = time.monotonic()
            if line.startswith(('PICK ', 'PLACE ')):
                edge, j0, j1 = line.split()
                self.table.magnet(edge, float(j0), float(j1))
            elif line.split()[:1] == ['QUEEN_PAWNS']:
                squares = tuple(line.split()[1:])
                if not self.displayed_queen_pawns or squares != self.displayed_queen_pawns[-1]:
                    self.displayed_queen_pawns.append(squares)
            elif line.startswith('DISPLAY '):
                _, elo, _, content = line.split(' ', 3)
                self.terminal_elo = int(elo)
                self.state, self.info = content.split('|', 1)
                check('Game stopped' not in self.state, f'Firmware stopped: {self.info}')
                if not self.state.startswith('White to move'):
                    self.waiting_for_white = False

    def press(self, key):
        self.pcb.stdin.write(key)
        self.pcb.stdin.flush()

    def run(self):
        del self.table.pieces['a1']  # First setup is intentionally missing the White rook.
        setup_pressed = False
        illegal_pressed = False
        deadline = time.monotonic() + 300  # Test runner limit only.
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.005)
            self.firmware_output()
            if time.monotonic() - self.last_progress >= 20:
                raise AssertionError(f'No firmware progress: {self.state} | {self.info}; '
                                     f'history {self.history}; transfers {self.table.records}; '
                                     f'verified Black moves {self.verified}')
            rclpy.spin_once(self.camera, timeout_sec=0)
            if self.state in OUTCOMES and self.next_verify is None:
                check(self.bad_setup and self.illegal, 'Missing setup or illegal retry')
                check(self.black_moves == self.verified and self.black_moves > 0, 'Unverified Black move')
                check(self.table.transfers >= self.black_moves, 'Missing physical transfers')
                if self.state != 'Draw':
                    winner = 'Black wins' if len(self.history) % 2 == 0 else 'White wins'
                    check(self.state == winner, 'Wrong winner on firmware display')
                    check(self.white.choose(self.history) in ('(none)', '0000'), 'Claimed a win with legal replies remaining')
                    check(self.white.in_check(self.history), 'Claimed a win in a stalemate')
                print(f'{self.state}; {len(self.history)} plies, {self.verified} verified Black moves, '
                      f'{self.table.transfers} transfers, {self.captures} Black captures, '
                      f'{self.castles} Black castles, {self.promotions} Black promotions. '
                      f'Firmware Elo {self.terminal_elo}.', flush=True)
                print('Game:', ' '.join(self.history), flush=True)
                return
            if self.state.startswith('Set Elo'):
                if 'improper' in self.info and not self.bad_setup:
                    self.table.pieces['a1'] = 'R'
                    self.bad_setup = True
                    self.press(b'b')
                elif not setup_pressed:
                    # A volatile result published before the test observer discovers
                    # its publishers may be absent from the test's move history.
                    if not all(self.node.count_publishers(sub.topic_name)
                               for sub in (self.engine, self.vision)):
                        continue
                    setup_pressed = True
                    self.press(b'k')
            if self.state.startswith('White to move') and not self.waiting_for_white and self.next_verify is None:
                # The display arrives over a pipe. ROS engine and camera callbacks
                # may still be queued when the virtual PCB announces the next turn.
                if len(self.history) % 2:
                    check('Illegal' not in self.info,
                          f'Unexpected rejected White move: {self.history[-1]}; history {self.history}')
                    continue
                if self.line and len(self.history) == len(self.line):
                    check(tuple(self.history) == self.line and self.verified == self.black_moves == len(self.line)//2,
                          'Unverified scripted line')
                    check(self.bad_setup and self.illegal, 'Missing setup or illegal retry')
                    if self.scenario == 'proxy':
                        self.verify_proxy()
                    else:
                        self.verify_specials()
                    return
                self.waiting_for_white = True
                if not illegal_pressed:
                    illegal_pressed = True
                    self.table.pieces['e7'] = self.table.pieces.pop('e2')  # Overwrites an opposing pawn: illegal.
                else:
                    if not self.illegal:
                        check('Illegal' in self.info, f'Illegal move accepted: {self.info}')
                        self.illegal = True
                        self.table.pieces['e7'], self.table.pieces['e2'] = 'p', 'P'
                    uci = self.line[len(self.history)] if self.line else self.white.choose(self.history)
                    if len(uci) == 5:
                        uci = uci[:4] + 'q'
                    self.table.white_move(uci)
                    self.proxy_queens.discard(uci[2:4])
                    self.history.append(uci)
                self.press(b'b')
        raise RuntimeError(f'Full-game test stalled at {self.state!r}, {self.info!r}; history {self.history}')


def run_in_namespace(binary, scenario):
    check({name for _,name in socket.if_nameindex()} == {'lo','chess_vcan'}, 'Expected isolated vcan namespace')
    config = yaml.safe_load((ROOT/'src/scara_chess_game/config/arm.yaml').read_text())
    config['depth_mm'] = {p: 100+i for i,p in enumerate('pnbrqk')}
    config['drop_slots'] = [[0.045, 0.01*i, 100] for i in range(20)]
    config['promotion_reserves'] = {'q': [[0.06, 0.0, 101]]}
    if scenario == 'proxy':
        config['promotion_reserves']['q'] = []
    with tempfile.TemporaryDirectory() as tmp, ExitStack() as stack:
        path = Path(tmp)/'arm.yaml'
        path.write_text(yaml.safe_dump(config))
        rclpy.init()
        stack.callback(rclpy.shutdown)
        node = rclpy.create_node('virtual_player_and_camera')
        stack.callback(node.destroy_node)
        white = WhitePlayer(stack)
        pcb = subprocess.Popen([binary], stdin=subprocess.PIPE, stdout=subprocess.PIPE)
        stack.callback(stop, pcb)
        game = Game(node, pcb, Table(config), white, scenario)
        engine_params = ['-p', 'movetime_ms:=80']
        engine_env = dict(os.environ)
        if scenario:
            wrapper = Path(__file__).with_name('fixtures') / 'special_moves.py'
            engine_params += ['-p', f'engine_path:={wrapper}']
            engine_env['SCARA_TEST_STOCKFISH'] = white.path
            engine_env['SCARA_TEST_SCENARIO'] = scenario
        game.camera = create_camera(lambda: game.table.pieces)
        stack.callback(game.camera.destroy_node)
        for package, name, params in (
            ('scara_chess_io', 'pcb_node', ['-p','can_interface:=chess_vcan']),
            ('scara_chess_rules', 'illegal_move_node', []),
            ('scara_chess_rules', 'stockfish_node', engine_params),
            ('scara_chess_game','orchestrator_node',['-p',f'arm_config:={path}'])):
            exe = Path(get_package_prefix(package))/'lib'/package/name
            proc = subprocess.Popen([exe, '--ros-args', *params],
                                    env=engine_env if name == 'stockfish_node' else None)
            stack.callback(stop, proc)
        game.run()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--inside', metavar='VIRTUAL_PCB', help=argparse.SUPPRESS)
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument('--specials', dest='scenario', action='store_const', const='specials',
                       help='Verify Black castling, en passant and a physical queen promotion')
    modes.add_argument('--proxy', dest='scenario', action='store_const', const='proxy',
                       help='Verify a pawn-shaped queen with no spare, including movement and capture')
    args = parser.parse_args()
    if args.inside:
        run_in_namespace(args.inside, args.scenario)
    else:
        with tempfile.TemporaryDirectory() as tmp:
            binary = Path(tmp)/'virtual_pcb'
            subprocess.run([sys.executable, FIRMWARE/'host/check.py','--build-virtual-pcb',binary], check=True)
            command = 'ip link set lo up && ip link add chess_vcan type vcan && ip link set chess_vcan up && exec "$@"'
            subprocess.run(['unshare','--user','--map-root-user','--net','sh','-ec', command,'sh',
                            sys.executable, __file__, '--inside', binary, *(['--' + args.scenario] if args.scenario else [])],
                           check=True, timeout=360,
                           env={**os.environ,'ROS_LOCALHOST_ONLY':'1','ROS_DOMAIN_ID':'182'})
