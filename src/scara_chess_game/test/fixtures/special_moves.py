#!/usr/bin/env python3
"""Restrict Stockfish to a legal test line while preserving its real UCI session."""
import os
import subprocess
import sys


LINE = (
    'g1f3', 'g8f6', 'g2g3', 'g7g6', 'f1g2', 'f8g7', 'e1g1', 'e8g8',
    'h2h3', 'b7b5', 'd2d3', 'b5b4', 'a2a4', 'b4a3', 'f3h4', 'a3a2',
    'd3d4', 'a2b1q',
)

# White captures the pawn-shaped queen only after it has made a queen move.
PROXY_LINE = LINE + ('b2b3', 'b1b3', 'c2b3', 'd7d5')
LINES = {'specials': LINE, 'proxy': PROXY_LINE}


def main():
    scripted = LINES[os.environ['SCARA_TEST_SCENARIO']]
    with subprocess.Popen([os.environ['SCARA_TEST_STOCKFISH']], stdin=subprocess.PIPE,
                          text=True) as engine:
        history = []
        try:
            for line in sys.stdin:
                command = line.strip()
                if command.startswith('position startpos'):
                    history = command.split()[3:]
                if command.startswith('go '):
                    if tuple(history) != scripted[:len(history)] or len(history) >= len(scripted):
                        raise ValueError(f'Unexpected position in test line: {history}')
                    go, _, allowed = command.partition(' searchmoves ')
                    move = scripted[len(history)]
                    if move not in allowed.split():
                        raise ValueError(f'Scripted move {move} is unavailable')
                    command = go + ' searchmoves ' + move
                print(command, file=engine.stdin, flush=True)
        finally:
            engine.stdin.close()


if __name__ == '__main__':
    main()
