#!/usr/bin/env python3
"""Restrict Stockfish to a legal test line while preserving its real UCI session."""
import os
import subprocess
import sys


LINE = (
    'g1f3', 'g8f6', 'g2g3', 'g7g6', 'f1g2', 'f8g7', 'e1g1', 'e8g8',
    'h2h3', 'b7b5', 'd2d3', 'b5b4', 'a2a4', 'b4a3', 'f3h4', 'a3a2',
    'd3d4', 'a2b1n',
)


def main():
    with subprocess.Popen([os.environ['SCARA_TEST_STOCKFISH']], stdin=subprocess.PIPE,
                          text=True) as engine:
        history = []
        try:
            for line in sys.stdin:
                command = line.strip()
                if command.startswith('position startpos'):
                    history = command.split()[3:]
                if command.startswith('go '):
                    if tuple(history) != LINE[:len(history)] or len(history) >= len(LINE):
                        raise ValueError(f'Unexpected position in test line: {history}')
                    command += ' searchmoves ' + LINE[len(history)]
                print(command, file=engine.stdin, flush=True)
        finally:
            engine.stdin.close()


if __name__ == '__main__':
    main()
