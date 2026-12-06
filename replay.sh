#!/usr/bin/env bash
set -eo pipefail

root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
if [[ -z "${ROS_DISTRO:-}" ]]; then
    for distro in lyrical jazzy; do
        if [[ -f "/opt/ros/$distro/setup.bash" ]]; then
            source "/opt/ros/$distro/setup.bash"
            break
        fi
    done
fi
if [[ -z "${ROS_DISTRO:-}" ]]; then
    printf '%s\n' 'Source a ROS 2 installation and see the README dependencies.' >&2
    exit 1
fi

cd "$root"
colcon build --symlink-install --packages-up-to hoop_tracking
source "$root/install/setup.bash"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-86}"
export ROS_AUTOMATIC_DISCOVERY_RANGE="${ROS_AUTOMATIC_DISCOVERY_RANGE:-LOCALHOST}"
exec ros2 launch hoop_tracking replay.launch.py "root:=$root" "$@"
