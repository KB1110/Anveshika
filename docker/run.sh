#!/usr/bin/env bash
# Open a shell (or run a command) in the Anveshika container with GPU and GUI access.
#   docker/run.sh
#   docker/run.sh ros2 launch anveshika_bringup anveshika_gz.launch.py
# Build output is kept in ANVESHIKA_WS (default ~/anveshika_ws), outside the repo.
set -e
REPO="$(cd "$(dirname "$(readlink -f "$0")")/.." && pwd)"
WS="${ANVESHIKA_WS:-$HOME/anveshika_ws}"
mkdir -p "$WS/src/Anveshika"

TTY=(); [ -t 0 ] && TTY=(-it)
exec docker run --rm "${TTY[@]}" --network host --ipc host --gpus all \
  -e NVIDIA_DRIVER_CAPABILITIES=all \
  -e __NV_PRIME_RENDER_OFFLOAD=1 -e __GLX_VENDOR_LIBRARY_NAME=nvidia \
  -e __EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/10_nvidia.json \
  -e ROS_DOMAIN_ID -e DISPLAY -e QT_X11_NO_MITSHM=1 -v /tmp/.X11-unix:/tmp/.X11-unix \
  -v "$WS":/ws -v "$REPO":/ws/src/Anveshika \
  anveshika:jazzy bash -c \
  'source /opt/ros/jazzy/setup.bash; [ -f install/setup.bash ] && source install/setup.bash; exec "${@:-bash}"' bash "$@"
