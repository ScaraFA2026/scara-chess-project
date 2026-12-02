#!/usr/bin/env bash
# Launch the integrated physical game from the Jetson.
set -eo pipefail
cd "$(dirname "$0")"
source /opt/ros/humble/setup.bash
source install/setup.bash
manifest=${SCARA_MODEL_MANIFEST:-$HOME/.local/share/scara-chess/v6/model.json}
port=${SCARA_PREVIEW_PORT:-8765}
python3 - "$manifest" <<'PY'
import json, sys
from pathlib import Path
import cv2
import numpy as np
m = Path(sys.argv[1])
data = json.loads(m.read_text())
net = cv2.dnn.readNetFromONNX(str(m.parent / data['model']))
net.setInput(np.zeros((64,1,96,96), np.float32))
p,t = net.forward([data['piece_logits'],data['team_logit']])
if p.shape != (64,7) or t.size != 64 or not all(np.isfinite(a).all() for a in (p,t)):
    raise RuntimeError('Invalid vision model output')
print('Vision model ready:', m)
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
