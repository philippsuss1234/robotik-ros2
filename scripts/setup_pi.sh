#!/usr/bin/env bash
set -euo pipefail
. /etc/os-release
pi_model=$(tr -d '\0' < /proc/device-tree/model 2>/dev/null || true)
if [[ "$VERSION_ID" != "24.04" || "$(uname -m)" != "aarch64" || "$pi_model" != "Raspberry Pi 5"* ]]; then
    echo 'Dieses Skript benötigt Ubuntu 24.04 auf einem Raspberry Pi 5 (ARM64).'
    exit 1
fi
if [[ "$(id -u)" == 0 ]]; then
    echo 'Bitte als persönlicher Ubuntu-Benutzer starten; sudo wird bei Bedarf verwendet.'
    exit 1
fi
sudo -v
# Ubuntu Pi images sometimes omit the update/backport suites required by ros-dev-tools.
sudo python3 - <<'PY'
from pathlib import Path
p = Path('/etc/apt/sources.list.d/ubuntu.sources')
s = p.read_text()
lines = s.splitlines()
for index, line in enumerate(lines):
    if line.startswith('Suites:') and 'noble' in line.split()[1:]:
        suites = line.split()[1:]
        for suite in ['noble-updates', 'noble-backports']:
            if suite not in suites:
                suites.append(suite)
        lines[index] = 'Suites: ' + ' '.join(suites)
updated = '\n'.join(lines) + '\n'
if updated != s:
    backup = p.with_name('ubuntu.sources.before-robotik-setup')
    if not backup.exists():
        backup.write_text(s)
    p.write_text(updated)
PY
sudo apt-get update
sudo env DEBIAN_FRONTEND=noninteractive apt-get upgrade -y
sudo apt-get install -y curl ca-certificates git openssh-server python3 python3-tk
ros_source_release=$(curl -fsSL --retry 3 https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest \
    | python3 -c 'import json,sys; print(json.load(sys.stdin)["tag_name"])')
ros_source_file=$(mktemp --suffix=.deb)
trap 'rm -f "$ros_source_file"' EXIT
curl -fL --retry 3 -o "$ros_source_file" \
    "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ros_source_release}/ros2-apt-source_${ros_source_release}.noble_all.deb"
sudo dpkg -i "$ros_source_file"
sudo apt-get update
sudo apt-get install -y ros-jazzy-desktop ros-dev-tools ros-jazzy-vision-msgs
if [[ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]]; then
    sudo rosdep init
fi
rosdep update --rosdistro jazzy
if ! grep -Fxq 'source /opt/ros/jazzy/setup.bash' "$HOME/.bashrc"; then
    printf '\n# ROS 2 Jazzy\nsource /opt/ros/jazzy/setup.bash\n' >> "$HOME/.bashrc"
fi
sudo systemctl enable --now ssh
printf '\nROS 2 Jazzy ist installiert. Netzwerkadressen:\n'
hostname -I
printf '\nBenutzer: %s\n' "$(id -un)"
printf 'Nun ein neues Terminal öffnen und den Talker/Listener-Test durchführen.\n'
