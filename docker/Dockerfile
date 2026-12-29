# ROS 2 Jazzy + Gazebo Harmonic, limited to what the Anveshika packages use.
FROM ros:jazzy-ros-base

RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-jazzy-ros-gz \
      ros-jazzy-rviz2 \
      ros-jazzy-xacro \
      ros-jazzy-robot-state-publisher \
      ros-jazzy-joint-state-publisher-gui \
      ros-jazzy-message-filters \
      ros-jazzy-octomap \
      ros-jazzy-octomap-msgs \
      ros-jazzy-cv-bridge \
      libgl1-mesa-dri \
      mesa-utils \
    && rm -rf /var/lib/apt/lists/*

# The base image already has an "ubuntu" user with uid/gid 1000, so files
# created in a mounted workspace stay owned by a uid 1000 host user.
RUN echo 'source /opt/ros/jazzy/setup.bash' >> /home/ubuntu/.bashrc \
 && echo '[ -f /ws/install/setup.bash ] && source /ws/install/setup.bash' >> /home/ubuntu/.bashrc \
 && mkdir -p /ws/src && chown -R ubuntu:ubuntu /ws

USER ubuntu
WORKDIR /ws
