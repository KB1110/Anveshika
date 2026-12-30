#!/usr/bin/env bash
# On the rover: open a shell (or run a command) in the anveshika:rover container, with access to
# the STM32, lidar and camera.
#   docker/rover.sh
#   docker/rover.sh ros2 launch anveshika_bringup anveshika_rover.launch.py
# Build output is kept in ANVESHIKA_WS (default ~/anveshika_ws), outside the repo.
set -e
REPO="$(cd "$(dirname "$(readlink -f "$0")")/.." && pwd)"
WS="${ANVESHIKA_WS:-$HOME/anveshika_ws}"
mkdir -p "$WS/src/Anveshika"

TTY=(); [ -t 0 ] && TTY=(-it)
# The host's own numbers of the groups that may use serial ports and cameras
GROUPS_=()
for group in dialout tty video plugdev; do
  id="$(getent group "$group" | cut -d: -f3)"
  [ -n "$id" ] && GROUPS_+=(--group-add "$id")
done
# All of /dev, so that devices still work after being unplugged and plugged in again
exec docker run --rm "${TTY[@]}" --network host --ipc host \
  -v /dev:/dev --device-cgroup-rule 'c *:* rmw' "${GROUPS_[@]}" \
  -e ROS_DOMAIN_ID -v "$WS":/ws -v "$REPO":/ws/src/Anveshika \
  anveshika:rover bash -c \
  'source /opt/ros/jazzy/setup.bash; source /opt/ydlidar/local_setup.bash; [ -f install/setup.bash ] && source install/setup.bash; exec "${@:-bash}"' bash "$@"
