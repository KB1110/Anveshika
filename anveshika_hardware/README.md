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

Not tested on hardware yet. The checklist below goes through every value that depends on the rover.

## Without the rover

    ros2 run anveshika_hardware fake_stm32 /tmp/stm32
    ros2 launch anveshika_bringup anveshika_rover.launch.py stm32_port:=/tmp/stm32 lidar:=false camera:=false
    ros2 run teleop_twist_keyboard teleop_twist_keyboard

## Setting up the Jetson

1. Install Docker. The Jetson's own Ubuntu version does not matter, except for the camera (step 5
   of the checklist).
2. Free the serial port on the 40-pin header, which is a login console by default:
   `sudo systemctl disable --now nvgetty`, then restart.
3. In the repo:

       docker build -t anveshika:rover -f docker/Dockerfile.rover docker
       docker/rover.sh colcon build --packages-up-to anveshika_bringup

4. Start everything:

       docker/rover.sh ros2 launch anveshika_bringup anveshika_rover.launch.py slam:=3d navigation:=true

   Leave out `slam` and `navigation` to only drive by hand. Add `arm:=true` for the arm, and
   `mission:=true` to fetch samples by itself.

## The arm when starting

The arm's servos get no pulses until the arm's node starts. They then go to the folded position at
full speed, as nobody knows where they are. **So fold the arm up by hand before starting it**: upper
arm leaning back, forearm level above the box and pointing ahead. If the Jetson's program stops,
the arm holds still where it is. If the STM32 stops, the servos lose their pulses and the arm can
drop.

To see the map, run rviz on a laptop in the same network, with the same `ROS_DOMAIN_ID` on both:

    docker/run.sh rviz2 -d /ws/src/Anveshika/anveshika_slam/rviz/slam_3d.rviz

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

## Checklist

Do it in this order, **wheels off the ground up to step 4**, with a hand on the battery switch.
Write the results into the file named at each step.

**1. Before connecting the motors** (`board.hpp`)
- [ ] Pins and I2C addresses match the rover, the chip's label says STM32F411,
      and the crystal's 25 (MHz).
- [ ] Battery dividers and current sensor give at most 3.3 V. Set `VOLTAGE_SCALE`, and
      `CURRENT_ZERO` and `CURRENT_SCALE` for the ACS758's version (on its label) and supply.
- [ ] The encoders are supplied with 5 V: a higher supply damages the STM32.
- [ ] Set `kp` and `ki` in `wheel_control.hpp` to 0. A wrong encoder direction then cannot make a wheel run away.
- [ ] Launch with `lidar:=false camera:=false`. The log says "Connected to the STM32", and
      `ros2 topic echo /diagnostics` shows no errors.

**2. Sensors** (`board.hpp`, `config/stm32.yaml`)
- [ ] Turn each wheel by hand ten times, forwards: its position in `/joint_states` grows by 62.8.
      Otherwise fix `COUNTS_PER_TURN`, `ENCODER_DIRECTION` or the pins.
- [ ] `/imu`, rover level: acceleration about +9.8 on z, about 0 on x and y. Nose up: x becomes
      positive. Left side up: y becomes positive. Turning left: positive turning speed on z.
      Otherwise fix `imu_mounting`.
- [ ] `/battery_1`, `/battery_2`: voltages match a multimeter, and the right one is in use. The
      current is near 0 with little switched on, and positive when driving.

**3. Steering and motors** (`board.hpp`)
- [ ] With an oscilloscope or logic analyser if you have one: a motor channel's pulse is 1500 us
      while standing still. Otherwise correct `PWM_CLOCK`.
- [ ] With no command and `kp` and `ki` still 0, no motor turns or hums. If they do, the pulses are
      off: correct `PWM_CLOCK`.
- [ ] With no command, all wheels point straight ahead. Otherwise fix `STEER_CENTRE`.
- [ ] Drive forward and left: the front wheels turn left and the back wheels right. Otherwise fix
      `STEER_DIRECTION` or the channels.
- [ ] All wheels roll forwards for a forward command, and `/joint_states` agrees. Otherwise fix
      `DRIVE_DIRECTION`.
- [ ] Raise the speed slowly from 0. If the wheels only start at an `effort` in `/joint_states`
      above about 0.1, the motor controllers ignore more than 50 us: set `DRIVE_DEAD_BAND` to 100.
- [ ] Drive at 0.15 m/s. In `/joint_states`, `effort` is the throttle (-1 to 1) and `velocity` the
      wheel's speed [rad/s]. Set `feed_forward` (`wheel_control.hpp`) to throttle divided by speed. The top speed is
      then 1 / `feed_forward`: keep `max_wheel_speed` in `drive.yaml` below 80% of it, times the
      wheel radius of 0.1 m.
- [ ] Set `kp` and `ki` again. The speed should settle within half a second without swinging. If
      it swings, halve both.

**4. Stopping by itself**
- [ ] While driving, close the launch: the wheels stop within half a second.
- [ ] While driving, unplug the serial line: the same.
- [ ] While driving, press the STM32's reset button: the wheels stop, then drive on.
- [ ] While driving, unplug one encoder: the wheels stop within 2 to 4 seconds, and the log
      says why.

**5. Lidar and camera, standing on the ground** (`params/` in `anveshika_bringup`)
- [ ] Tilt the camera 20 degrees down, or measure its tilt and set `camera_tilt` in
      `anveshika_description/urdf/rover.xacro`.
- [ ] Stand a box to the left of the rover, then in front: `/scan` in rviz shows it there.
      Otherwise fix `inverted` or `reversion`.
- [ ] `ros2 topic hz /scan`: 10. `/realsense_d435i/color/image` and `/depth/depth_image`: about 30.
      If the camera is not found, the Jetson's kernel lacks its driver: install librealsense's
      udev rules on the Jetson, outside Docker, and use a USB 3 port.
- [ ] Load with `slam:=3d`: `htop` shows no core at 100% all the time. Otherwise lower the
      camera's 30 pictures a second to 15.

**6. First drives, flat ground**
- [ ] Drive 5 m straight: `/odom` agrees within 10 cm. Otherwise correct `wheel_radius`.
- [ ] Turn on the spot ten times in ackermann mode: `/odom` agrees within half a turn. Then in
      differential mode, and correct `skid_factor`.
- [ ] Turn the steering quickly from side to side under the rover's weight. The servos must keep
      up with the model in rviz. Otherwise lower `steer_speed`.
- [ ] A 20 m loop with `slam:=3d` ends where it began, within 30 cm.

**7. Slopes** (`navigation.yaml`)
- [ ] Drive by hand up slopes of about 15, 25 and 35 degrees, on each kind of ground. Compare
      the wheels' speed in `/odom` with the camera's in `/visual_odom`: that is the slip. Set
      `max_climb` to the steepest one with less than a third lost.
- [ ] Record these drives, so that the slip and SLAM settings can be tuned on them later:
      `ros2 bag record -s mcap /scan /imu /depth/points /odom /visual_odom /visual_odom/raw
      /odometry/filtered /wheel_grip /joint_states /tf /tf_static /diagnostics /battery_1
      /battery_2`
- [ ] Stop halfway up: the rover stays where it is.
- [ ] Let the navigator drive to a goal behind a ditch: it stops before the edge or goes around.

**8. Arm, standing on flat ground** (`ARM_ZERO` and `ARM_SCALE` in `board.hpp`)

The servos' zero positions and directions come from the old code. The directions of the base and of
wrist 2 were only worked out from how it used them.
- [ ] Refit the shoulder's horn, as the claw does not reach lying samples with the old position:
      turn the servo to 90 degrees (1500 us), take the horn off, and put it back on with the upper
      arm leaning 20 degrees forward from upright instead of standing upright. Nothing may be in
      the way when the upper arm leans forward to 20 degrees below level. If the teeth only allow
      e.g. 17 degrees, `ARM_ZERO` of the shoulder is 1500 + 17 x 11.1 us, and its limits in
      `arm.xacro` and `arm_control.hpp` are 17 - 90 and 17 + 90 degrees. It has to be 15 to 25.
- [ ] With only the claw's servo connected, then one more at a time from the hand to the base:
      fold the arm by hand, launch with `arm:=true`, and compare the arm with the model in rviz.
      The joint must not move away from the folded position. If it goes the other way, change the
      sign of its `ARM_SCALE`; if it is a little off, its `ARM_ZERO`. Switch off before each change.
- [ ] Put a sample upright 55 cm ahead of the rover's middle and pick it up:

          ros2 action send_goal /arm/pick anveshika_interfaces/action/Pick "{sample: {header: {frame_id: base_footprint}, pose: {position: {x: 0.55, z: 0.1}, orientation: {w: 1.0}}}, diameter: 0.05, length: 0.2}"

      Watch that all joints turn the right way, and be ready to switch off. The claw must end up
      around the sample.
- [ ] Then one that lies crosswise 46 cm ahead. The fingertips stop 1 cm above the ground, so be
      ready to switch off:

          ros2 action send_goal /arm/pick anveshika_interfaces/action/Pick "{sample: {header: {frame_id: base_footprint}, pose: {position: {x: 0.46, z: 0.025}, orientation: {x: 0.7071, w: 0.7071}}}, diameter: 0.05, length: 0.2}"
- [ ] Measure the arm's lengths and where it stands, and correct them in
      `anveshika_description/urdf/arm.xacro`.
- [ ] The claw holds the sample while the rover drives over bumps. Otherwise lower `claw_closed` in
      `anveshika_arm/config/arm.yaml`.
- [ ] While the arm moves, stop the arm's node: it holds still.

**9. Camera and mission** (`anveshika_detection/config/detection.yaml`, `anveshika_mission/config/mission.yaml`)
- [ ] Show `/detection/image` in rviz or rqt: the sample and the container are marked, in sunlight
      and in shade, and nothing else is. Otherwise change the colours.
- [ ] The distance written there agrees with a tape measure within 2 cm, at 80 cm.
- [ ] Set the sites, and start with one sample on flat ground:
      `ros2 service call /mission/start std_srvs/srv/Trigger`. `/mission/stop` stops it.
