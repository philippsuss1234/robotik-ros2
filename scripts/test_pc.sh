#!/usr/bin/env bash
set -e
cd "$(dirname "$0")/.."
source /opt/ros/jazzy/setup.bash
source .venv/bin/activate
source install/setup.bash
exec python tests/pc_integration_smoke.py "$@"
