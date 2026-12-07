#!/bin/bash
# Nav2 with no floor map: start_nav2_explore.sh. Normally called by Lite3.nav_start(explore=True).
# The Orin's nav.sh explore: CMU FAR routes through what has been seen so far and on into the unknown,
# Nav2's MPPI walks to each of its waypoints (same collision monitor, camera and sonars as on a floor),
# GLIM_ext maps the run. No floor, no 3D localizer: "the map" is the Orin's odom, and robot/orin_nav.py
# explore passes his pose in it as /localized, so goals go in as on a floor.
ENV_DIR="$(cd "$(dirname "${BASH_SOURCE[0]:-$0}")" && pwd)"
source "$ENV_DIR/lite3_env.sh"
# voa replaces every velocity with its own: off for Nav2, as on a floor (start_nav2_map.sh)
sudo -n /usr/bin/systemctl stop voa_ros2.service \
    || { echo "could not stop voa_ros2 (env/sudoers-lite3-camera)" >&2; exit 1; }
python3 -m robot.sonar_range &
ORIN_SSH="ssh -o BatchMode=yes -o ConnectTimeout=5 -o ServerAliveInterval=2 -o ServerAliveCountMax=3 lite3@192.168.1.5"
sleep infinity | $ORIN_SSH "~/bin/nav.sh explore" &
python3 -m robot.orin_nav explore ${ORIN_NAV_DRY:+dry} &
wait
