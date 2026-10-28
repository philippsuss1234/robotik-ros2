#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
if [[ ! -f /opt/ros/jazzy/setup.bash ]]; then
    echo "ROS 2 Jazzy fehlt. Bitte zuerst die Jazzy-Umgebung einrichten." >&2
    exit 1
fi
python3 -m venv --system-site-packages .venv
touch .venv/COLCON_IGNORE
if [[ "$(uname -m)" == "x86_64" ]]; then
    .venv/bin/python -m pip install torch==2.9.0 torchvision==0.24.0 --index-url https://download.pytorch.org/whl/cpu
else
    # ARM64 wheels still need to be verified on the Pi.
    .venv/bin/python -m pip install torch==2.9.0 torchvision==0.24.0
fi
.venv/bin/python -m pip install -r requirements-vision.txt
