# Anveshika

A 4-wheeled rover with a robotic arm that finds its way over rough ground, picks up samples and drops
them into a container by itself. ROS 2 Jazzy and Gazebo Harmonic, in Docker.

## Status

The code is complete. Everything works in the simulator, including the whole mission. The STM32
firmware and the setup for the real rover are written, but have not run on the rover yet.

## Features

- Three drive modes: ackermann, omni and differential
- 3D SLAM with Cartographer, from the depth camera, lidar, IMU, wheels and visual odometry
- Finds ditches and steep slopes, and stops before them
- Plans paths over the terrain with hybrid A*
- Finds red samples and the blue container with the depth camera
- 5-joint arm that picks up standing and lying samples
- Mission: fetches samples from given sites, drops them into the container and drives to the exit
- Keyboard control of the rover and the arm
- Firmware for the STM32F411, and a stand-in for it to try things without the rover

## Setup

Needs Docker, and an NVIDIA GPU for the simulator.

    docker build -t anveshika:jazzy docker
    docker/run.sh colcon build --packages-up-to anveshika_bringup

`docker/run.sh` runs a command in the container, or opens a shell without one. The build output is
kept in `~/anveshika_ws`.

For the real rover, see [anveshika_hardware/README.md](anveshika_hardware/README.md).

## Simulator

    docker/run.sh ros2 launch anveshika_bringup anveshika_gz.launch.py

Useful arguments: `world:=rough_terrain.sdf` (or `flat.sdf`, `arena.sdf`), `samples:=true` for two
samples and the container on the rough terrain, `use_rviz:=false` and `headless:=true`.

## Mission

Each in its own terminal:

    docker/run.sh ros2 launch anveshika_bringup anveshika_gz.launch.py world:=rough_terrain.sdf samples:=true use_rviz:=false
    docker/run.sh ros2 launch anveshika_slam anveshika_slam.launch.py
    docker/run.sh ros2 launch anveshika_navigation navigation.launch.py
    docker/run.sh ros2 launch anveshika_mission mission.launch.py

Then start it. `/mission/stop` stops it:

    docker/run.sh ros2 service call /mission/start std_srvs/srv/Trigger

The sites of the samples, the container and the exit are in
`anveshika_mission/config/mission.yaml`. To only drive to one place, leave out the mission and set a
2D Goal Pose in rviz.

## Driving by hand

With the simulator or the rover running, in a second terminal:

    docker/run.sh ros2 run anveshika_teleop teleop      # simulator
    docker/rover.sh ros2 run anveshika_teleop teleop    # on the rover, over ssh

| Keys | |
|---|---|
| W, A, S, D | Drive forward, left, reverse or right, until X |
| Q, E | Turn in place, left or right |
| X | Stop everything: wheels, arm, navigator and mission |
| I, K | Faster, slower |
| J, L | Steer the wheels 5 degrees to the left or right, driving or standing |
| B, N, M | Ackermann, omni or differential mode. Stops the rover and straightens the wheels |
| Numpad 4, 6 | Arm: base left, right |
| Numpad 8, 2 | Shoulder forward, back |
| Numpad 9, 3 | Elbow opens, folds |
| Numpad 7, 1 | Wrist up, down |
| Numpad /, * | Wrist turns left, right |
| Numpad +, - | Claw opens, closes |
| Numpad 5, 0 | Stop the arm, fold it up |

- A and D drive in the tightest curve in ackermann, sideways in omni, and around the wheels of that
  side in differential mode. There, J and L do nothing.
- Each press moves an arm joint by 2 degrees. Hold the key to keep it moving.
- The arm stops before it hits the rover, but it does not know where the ground is.
  If 0 finds no clear way to fold it up, first move it away from the rover by hand.
- Driving or moving the arm ends a running mission.
- If the connection to the terminal breaks, the rover stops within about 1.5 s. Do not run this in
  tmux or screen on the rover: they would hide that.
- With SLAM in 3D, the rover also stops by itself before ground that is too steep. To switch that
  off: `ros2 param set /drive safety_stop false`.

## Packages

| Package | |
|---|---|
| `anveshika_bringup` | Launch files, worlds and settings for the simulator and the rover |
| `anveshika_description` | Model of the rover, arm and sensors |
| `anveshika_drive` | Drive modes, wheel odometry and safety stop |
| `anveshika_slam` | Mapping and localization |
| `anveshika_terrain` | Slopes and ditches around the rover |
| `anveshika_navigation` | Path planning and following |
| `anveshika_detection` | Finds the samples and the container |
| `anveshika_arm` | Plans and runs the arm's motions |
| `anveshika_mission` | The whole task, step by step |
| `anveshika_teleop` | Keyboard control |
| `anveshika_hardware` | STM32 firmware and its connection to ROS |
| `anveshika_interfaces` | Messages and actions |

## License

GNU General Public License v3.0, see [LICENSE](LICENSE).
