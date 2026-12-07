#!/usr/bin/env bash
# Launch the integrated physical game from the Jetson.
set -eo pipefail
cd "$(dirname "$0")"
source /opt/ros/humble/setup.bash
source install/setup.bash
manifest=${SCARA_MODEL_MANIFEST:-$PWD/src/scara_chess_vision/models/v6-team-rotation/model.json}
port=${SCARA_PREVIEW_PORT:-8765}
python3 - "$manifest" <<'PY'
import sys
from pathlib import Path
import numpy as np
from ament_index_python.packages import get_package_prefix
sys.path.insert(0, str(Path(get_package_prefix('scara_chess_vision')) / 'lib/scara_chess_vision'))
from vision_processing import PieceClassifier
classifier = PieceClassifier(sys.argv[1])
classifier.classify(np.zeros((64,1,96,96), np.float32))
print('Vision model ready:', sys.argv[1], classifier.preprocessing)
PY
interface=${SCARA_CAN_INTERFACE:-}
if [[ -z "$interface" ]]; then
    shopt -s nullglob
    adapters=(/dev/serial/by-id/*mjbots*fdcanusb*)
    if (( ${#adapters[@]} > 1 )); then
        echo "Select one adapter with SCARA_CAN_INTERFACE." >&2
        exit 1
    fi
    interface=${adapters[0]:-can0}
fi
if [[ "$interface" == /dev/* ]]; then
    [[ -r "$interface" && -w "$interface" ]] || { echo "Cannot access $interface" >&2; exit 1; }
elif ! ip -details link show "$interface" | grep -q '<[^>]*UP[,>]'; then
    sudo ip link set "$interface" up type can bitrate 1000000 dbitrate 5000000 fd on
fi
printf 'Game bus: %s\nLive inference: http://127.0.0.1:%s\n' "$interface" "$port"
rviz_pid=
trap 'if [[ -n "$rviz_pid" ]]; then kill "$rviz_pid" 2>/dev/null || true; fi' EXIT
if [[ -n "${DISPLAY:-}" ]] && command -v rviz2 >/dev/null; then
    rviz2 -d "$PWD/scripts/chess.rviz" &
    rviz_pid=$!
fi
ros2 launch scara_chess_game game.launch.py "can_interface:=$interface" "model_manifest:=$manifest" "preview_port:=$port"
