#!/usr/bin/env bash
set -e
cd "$(dirname "$0")/.."
if [[ ! -x .venv/bin/python || ! -f install/setup.bash ]]; then
    echo "Bitte zuerst die Einrichtung aus docs/PC_INTEGRATION.md ausführen." >&2
    exit 1
fi
source /opt/ros/jazzy/setup.bash
source .venv/bin/activate
source install/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
exec ros2 launch project_bringup team_pc.launch.py dashboard:=true "$@"
