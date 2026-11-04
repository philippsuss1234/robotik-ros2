#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
if [[ ! -f /opt/ros/jazzy/setup.bash ]]; then
    echo "ROS 2 Jazzy fehlt. Bitte zuerst die Jazzy-Umgebung einrichten." >&2
    exit 1
fi
python3 -m venv --system-site-packages .venv
touch .venv/COLCON_IGNORE
# Official CPU wheels are available for both x86_64 and Raspberry Pi aarch64.
# Avoid downloading CUDA libraries and a second copy of wheel files on the SD card.
.venv/bin/python -m pip install --no-cache-dir torch==2.9.0 torchvision==0.24.0 --index-url https://download.pytorch.org/whl/cpu
.venv/bin/python -m pip install --no-cache-dir -r requirements-vision.txt
