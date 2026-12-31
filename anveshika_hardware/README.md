# The real rover

The Jetson runs ROS. An STM32F411 Black Pill runs the motors, steering, arm, wheel encoders, IMU
and battery sensors, and talks to the Jetson over a serial line. `stm32_node` gives it the same
topics as the simulator, so drive control, SLAM and navigation are the same in both.

| | |
|---|---|
| `firmware/` | Program for the STM32. **`src/board.hpp` holds the wiring, motors, encoders and batteries** |
| `include/.../protocol.hpp` | Messages between the two |
| `include/.../wheel_control.hpp` | Speed control, steering speed, and when to stop, with their settings |
| `include/.../arm_control.hpp` | How fast and how far the arm's servos may turn |
| `src/stm32_node.cpp` | ROS side |
| `src/fake_stm32.cpp` | Stands in for the STM32, to try things without the rover |

Not tested on hardware yet.

## Without the rover

    ros2 run anveshika_hardware fake_stm32 /tmp/stm32
    ros2 launch anveshika_bringup anveshika_rover.launch.py stm32_port:=/tmp/stm32 lidar:=false camera:=false
    ros2 run anveshika_teleop teleop

## Setting up the Jetson

1. Install Docker. The Jetson's own Ubuntu version does not matter, except for the camera: if it is
   not found, install librealsense's udev rules on the Jetson, outside Docker, and use a USB 3 port.
2. Free the serial port on the 40-pin header, which is a login console by default:
   `sudo systemctl disable --now nvgetty`, then restart.
3. In the repo:

       docker build -t anveshika:rover -f docker/Dockerfile.rover docker
       docker/rover.sh colcon build --packages-up-to anveshika_bringup

4. Start everything:

       docker/rover.sh ros2 launch anveshika_bringup anveshika_rover.launch.py slam:=3d navigation:=true

   Leave out `slam` and `navigation` to only drive by hand. Add `arm:=true` for the arm, and
   `mission:=true` to fetch samples by itself.

To see the map, run rviz on a laptop in the same network, with the same `ROS_DOMAIN_ID` on both:

    docker/run.sh rviz2 -d /ws/src/Anveshika/anveshika_slam/rviz/slam_3d.rviz

## The arm

**The shoulder's horn must sit 20 degrees farther forward than at first**, or the claw does not reach
samples that lie on the ground: with the servo at 90 degrees (1500 us), the upper arm leans 20
degrees forward from upright. If the teeth only allow another angle, 15 to 25 degrees work. For 17,
for example, `ARM_ZERO` of the shoulder in `board.hpp` is 1500 + 17 x 11.1 us, and its limits in
`arm.xacro` and `arm_control.hpp` are 17 - 90 and 17 + 90 degrees.

The arm's servos get no pulses until the arm's node starts. They then go to the folded position at
full speed, as nobody knows where they are. **So fold the arm up by hand before starting it**: upper
arm leaning back, forearm level above the box and pointing ahead. If the Jetson's program stops,
the arm holds still where it is. If the STM32 stops, the servos lose their pulses and the arm can
drop.

## Flashing the STM32

Install PlatformIO (`pip install platformio`), connect an ST-Link to the four pins at the end of
the board, and in `firmware/`:

    pio run -t upload

Or without an ST-Link: set `upload_protocol = dfu` in `platformio.ini`, connect USB, hold BOOT0
while pressing reset, and run the same command.

## Proposed wiring

| STM32 | To |
|---|---|
| PA3 (RX), PA2 (TX) | Jetson pins 8 (TX) and 10 (RX), and ground to ground. Both are 3.3 V |
| PB8 (SCL), PB9 (SDA) | PWM driver (PCA9685) and BNO055. The PWM driver's outputs go to the servos and motor controllers |
| PB12 | PWM driver's OE, with 10k to 3.3 V |
| PWM driver, outputs 8 to 13 | Arm: base, shoulder, elbow, wrist 1 (roll), wrist 2 (tilt), claw |
| PA6 PA7, PB6 PB7 | Encoders front left, back left (A, B) |
| PA8 PA9, PA15 PB3 | Encoders front right, back right (A, B) |
| 5 V | Supply of the encoders. Not the battery: these pins take at most 5 V |
| PA4, PA5 | Battery voltages, through dividers: at most 3.3 V |
| PB0 | Current sensor (ACS758): at most 3.3 V, so run it on 3.3 V or use a divider |
| PB13 | High when battery 2 is in use |

The OE wire matters: the PWM driver keeps repeating its last pulses, so without it the rover
drives on if the STM32 loses power or its program stops.
