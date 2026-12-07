# R600

[![License](https://img.shields.io/badge/License-Apache_2.0-green?style=flat-square&)](https://opensource.org/licenses/Apache-2.0/)
[![ubuntu24](https://img.shields.io/badge/-UBUNTU_24.04-E95420?style=flat-square&amp;logo=ubuntu&amp;logoColor=white)](https://releases.ubuntu.com/noble/)
[![jazzy](https://img.shields.io/badge/-JAZZY-22314E?style=flat-square&amp;logo=ros&amp;logoColor=white)](https://docs.ros.org/en/jazzy/index.html)

## Overview

ROS 2 software stack for the R600 — a differential-drive mobile robot with lift, safety laser scanner, IMU and depth camera hardware.  
This repository contains all packages needed to bring up the robot, control its hardware, and inspect its state.

## Packages

| Package                                               | Description                                                 |
| ----------------------------------------------------- | ----------------------------------------------------------- |
| [`r600_bringup`](r600_bringup/)                       | Launch files and configuration for the R600                 |
| [`r600_control_board`](r600_control_board/)           | Serial driver for the control board                         |
| [`r600_description`](r600_description/)               | URDF model and RViz configuration                           |
| [`r600_hardware_interface`](r600_hardware_interface/) | `ros2_control` hardware interface for the CAN motor drivers |
| [`r600_interfaces`](r600_interfaces/)                 | Messages, services and actions                              |
| [`r600_lift_driver`](r600_lift_driver/)               | Modbus RTU driver for the lift servo and limit sensors      |

## Prerequisites

- Ubuntu 22.04 (PREEMPT_RT kernel)
- ROS 2 Jazzy
- `ros2_control` / `ros2_controllers`
- `diff_drive_controller`, `joint_state_broadcaster`
- `can-utils` (for CAN motor communication)
- `libserial-dev` (for the control board)
- `libmodbus-dev` (for the lift servo)
- `libgpiod-dev` (for the lift limit sensors)

## Build

```shell
cd ~/colcon_ws/
rosdep install --from-paths src --ignore-src -y
colcon build --packages-select \
  r600_interfaces \
  r600_description \
  r600_control_board \
  r600_hardware_interface \
  r600_lift_driver \
  r600_bringup
source install/setup.bash
```

To build the entire workspace:

```shell
colcon build
source install/setup.bash
```

## Launch

### Robot base (ros2_control + diff-drive controller)

Launches `ros2_control_node`, `robot_state_publisher`, `joint_state_broadcaster`, and `r600_base_controller`.

```shell
ros2 launch r600_bringup robot_launch.py
```

### Peripherals (control board + lift)

Launches `r600_control_board` and `r600_lift_driver`.

```shell
ros2 launch r600_bringup bringup_launch.py
```

### Sensors

Launches the HWT601 IMU, the front and rear SICK safety laser scanners, and the RealSense camera.

```shell
ros2 launch r600_bringup sensor_launch.py
```

> [!NOTE]
> On the robot PC, these launch files start automatically at boot as systemd services.

## Interfaces

### Messages (`r600_interfaces/msg`)

| Message                | Description                              |
| ---------------------- | ---------------------------------------- |
| `BatteryFeedback`      | Battery voltage, current, and state      |
| `ControlBoardFeedback` | Aggregated control board status          |
| `LiftError`            | Lift error codes                         |
| `LiftFeedback`         | Lift motion, limit sensors, and position |
| `ProtectionStatus`     | Battery protection flags                 |
| `RobotFeedback`        | Top-level robot feedback                 |

### Services (`r600_interfaces/srv`)

| Service       | Description               |
| ------------- | ------------------------- |
| `SetCharging` | Enable / disable charging |
| `SetLED`      | Control onboard LEDs      |

### Actions (`r600_interfaces/action`)

| Action        | Description              |
| ------------- | ------------------------ |
| `ControlLift` | Move the lift up or down |

## License

Apache License 2.0 — see [LICENSE](LICENSE).
