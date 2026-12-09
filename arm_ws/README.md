# Robot arm: URDF, simulation and hardware control

Built for **ROS 2 Humble** with **Gazebo Fortress** (Ubuntu 22.04).

## Packages
| Folder | Content |
|---|---|
| `src/arm_description` | URDF (xacro), RViz2 config |
| `src/arm_gazebo` | World, controllers, simulation launch file |
| `src/arm_control` | Publisher, slider GUI, kinematics, pick and place server |
| `src/arm_interfaces` | `PickAndPlace.action` |
| `src/arm_hardware` | Serial bridge node |
| `firmware/arm_firmware` | Microcontroller sketch |

## Dependencies
    sudo apt install ros-humble-ros-gz ros-humble-ign-ros2-control \
      ros-humble-ros2-control ros-humble-ros2-controllers ros-humble-xacro \
      ros-humble-joint-state-publisher-gui python3-serial python3-tk

## Build
    cd <this repository>
    source /opt/ros/humble/setup.bash
    colcon build --symlink-install
    source install/setup.bash

## Run
Model only (RViz2 with sliders):

    ros2 launch arm_description display.launch.py

Full pipeline, one terminal each (source `install/setup.bash` in every terminal):

    ros2 launch arm_gazebo sim.launch.py
    ros2 run arm_hardware serial_bridge --ros-args -p port:=/dev/ttyACM0
    ros2 run arm_control slider_gui

Without a board, add `-p dry_run:=true` to the bridge.

Automatic demo instead of the GUI:

    ros2 run arm_control trajectory_publisher

## Transport and message format
USB serial at 115200 baud (pyserial). The bridge sends ASCII frames:

    <joint1,joint2,joint3,joint4,gripper>
    <136,119,124,107,10>      (example)

Values are integer servo angles from 0 to 180 degrees.

* Arm joints: `90 + direction * degrees(radians) + offset`, clamped to 0..180.
* Gripper: 0.0 m (closed) to 0.015 m (open) maps to `gripper_closed_deg` .. `gripper_open_deg`.
* The bridge interpolates over `time_from_start` at 50 Hz.

## Wiring
| Servo | Arduino Uno/Nano pin | ESP32 pin |
|---|---|---|
| joint1 (base rotation) | 9 | GPIO13 |
| joint2 | 10 | GPIO14 |
| joint3 (optional) | 11 | GPIO27 |
| joint4 (optional) | 6 | GPIO26 |
| gripper (optional) | 5 | GPIO25 |

Power the servos from an external 5 V supply and connect its ground to the board's GND.

## Firmware
Open `firmware/arm_firmware/arm_firmware.ino` in the Arduino IDE, select the board and port,
and upload. ESP32 boards also need the `ESP32Servo` library. Close the Serial Monitor
before starting the bridge.

## Calibration
    ros2 run arm_hardware serial_bridge --ros-args -p port:=/dev/ttyACM0 \
      -p directions:="[1, -1, 1, 1]" -p offsets:="[0.0, 5.0, 0.0, 0.0]" \
      -p gripper_closed_deg:=10.0 -p gripper_open_deg:=90.0

## Lab 3: autonomous pick and place
Start each command in its own terminal. `lab:=3` loads the arm dimensions of the Lab 3 figure.

    ros2 launch arm_gazebo sim.launch.py lab:=3
    ros2 run arm_hardware serial_bridge --ros-args -p port:=/dev/ttyACM0
    ros2 run arm_control pick_and_place_server

Send a goal:

    ros2 action send_goal /pick_and_place arm_interfaces/action/PickAndPlace \
      "{pick_pose: {position: {x: 0.1, y: 0.0, z: 0.2}}, drop_pose: {position: {x: 0.2, y: 0.1, z: 0.05}}}" \
      --feedback

The server reads the link lengths from `/robot_description`, so it always matches the loaded model.
The pose orientation is ignored: the tool points as close to straight down as the joint limits allow.

Kinematics tests:

    cd src/arm_control && python3 -m pytest test

The DH parameters and IK derivation are in `docs/kinematics.md`.

## ROS 2 Inspection & Debugging

After launching the simulation and starting the required nodes, use the following commands to inspect the ROS 2 system.

### Inspect active nodes and topics

```bash
ros2 node list
ros2 topic list
```

### Inspect topic communication

Check which nodes publish and subscribe to the arm trajectory topic:

```bash
ros2 topic info /arm_controller/joint_trajectory
```

Read the current joint states:

```bash
ros2 topic echo /joint_states --once
```

### Check controllers

```bash
ros2 control list_controllers
```

The following controllers should be active:

- `joint_state_broadcaster`
- `arm_controller`
- `gripper_controller`

### Inspect available actions

```bash
ros2 action list
```

The `/pick_and_place` action should be available when the action server is running.

Display the PickAndPlace action interface definition:

```bash
ros2 interface show arm_interfaces/action/PickAndPlace
```

### Kinematics tests

Run the kinematics unit tests:

```bash
cd ~/arm_ws/src/arm_control
python3 -m pytest test
```
