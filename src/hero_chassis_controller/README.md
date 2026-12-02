# hero_chassis_controller

## Overview

This is a four-wheel chassis velocity controller for the RoboMaster hero chassis, built on ros_control. It
subscribes to `/cmd_vel`, tracks the target wheel speeds with four independent PID loops, and sends the resulting
efforts to M3508 motors through `rm_hw`. A first-order low-pass filter is applied to the measured wheel velocities.

**Keywords:** RoboMaster, ROS, ros_control

### License

The source code is released under a MIT license.

**Author: Cai Zekai<br />
Maintainer: Cai Zekai, czk3091084877@qq.com**

The hero_chassis_controller package has been tested under [ROS] Noetic on Ubuntu 20.04. This is research code,
expect that it changes often and any fitness for a particular purpose is disclaimed.

## Installation

### Building from Source

#### Dependencies

- [Robot Operating System (ROS)](http://wiki.ros.org) (middleware for robotics),
- [rm_hw](https://github.com/rm-controls/rm_control) (hardware interface for RoboMaster motors),
- [rm_description_for_task](https://github.com/Bluefairy-ljy/rm_description_for_task) (simulation only),
- controller_interface
- forward_command_controller
- hardware_interface
- pluginlib
- control_toolbox
- realtime_tools
- geometry_msgs

#### Building

To build from source, clone this repository as your catkin workspace and compile it using

```bash
git clone git@github.com:zack31705/DX_final_test_ws.git catkin_ws
cd catkin_ws
rosdep install --from-paths src --ignore-src
catkin build
```

## Usage

Run the controller with a single M3508 motor on `can0`:

```bash
sudo ip link set can0 up type can bitrate 1000000
roslaunch hero_chassis_controller single_motor.launch
```

Run the hero chassis simulation and controller with:

```bash
roslaunch hero_chassis_controller run_simulation_and_controller.launch
```

## Config files

Config files are stored in `config`.

* **controllers.yaml** Params of hero_chassis_controller and joint_state_controller.
* **single_motor.yaml** `rm_hw` params for the single motor setup: CAN bus, actuator IDs (0x201 to 0x204), loop
  rate and thread priority.

## Launch files

* **single_motor.launch:** `rm_hw` with one M3508 on `can0` and the controller spawner.
* **run_simulation_and_controller.launch:** Hero chassis only simulation and hero chassis controller.

## Bugs & Feature Requests

Please report bugs and request features using
the [Issue Tracker](https://github.com/zack31705/DX_final_test_ws/issues).

[ROS]: http://www.ros.org
