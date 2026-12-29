# ROS 2 Jazzy + Gazebo Harmonic, limited to what the Anveshika packages use.
FROM ros:jazzy-ros-base AS base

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

# SLAM
RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-jazzy-cartographer-ros \
    && rm -rf /var/lib/apt/lists/*

# Keyboard driving
RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-jazzy-teleop-twist-keyboard \
    && rm -rf /var/lib/apt/lists/*

# 3D map
RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-jazzy-octomap-server \
    && rm -rf /var/lib/apt/lists/*

# Visual odometry, and the filter that blends it with the wheels and IMU
RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-jazzy-robot-localization \
      ros-jazzy-rtabmap-odom \
    && rm -rf /var/lib/apt/lists/*

# Gazebo's physics plugin with contact fixes (see the patch), at the installed version
FROM base AS physics
COPY gz-physics-contacts.patch /tmp/
RUN . /opt/ros/jazzy/setup.sh \
 && version=$(basename /opt/ros/jazzy/opt/gz_physics_vendor/lib/libgz-physics7.so.7.*.* | sed 's/.*\.so\.//') \
 && git clone --depth 1 -b "gz-physics7_$version" https://github.com/gazebosim/gz-physics /tmp/src \
 && cd /tmp/src \
 && git apply /tmp/gz-physics-contacts.patch \
 && cmake -B build -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
      -DSKIP_dartsim=ON -DSKIP_bullet=ON -DSKIP_tpe=ON \
 && cmake --build build -j4 \
 && mkdir /out \
 && cp -L build/lib/libgz-physics7-bullet-featherstone-plugin.so \
      /out/libanveshika-bullet-featherstone-plugin.so

FROM base
# Picked up by anveshika_gz.launch.py
COPY --from=physics /out/ /opt/anveshika/physics/
ENV GZ_SIM_PHYSICS_ENGINE_PATH=/opt/anveshika/physics

# The base image already has an "ubuntu" user with uid/gid 1000, so files
# created in a mounted workspace stay owned by a uid 1000 host user.
RUN echo 'source /opt/ros/jazzy/setup.bash' >> /home/ubuntu/.bashrc \
 && echo '[ -f /ws/install/setup.bash ] && source /ws/install/setup.bash' >> /home/ubuntu/.bashrc \
 && mkdir -p /ws/src && chown -R ubuntu:ubuntu /ws

USER ubuntu
WORKDIR /ws
