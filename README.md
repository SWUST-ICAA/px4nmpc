# px4nmpc
![Group](https://img.shields.io/badge/Group-SWUST--ICAA-success)
![License](https://img.shields.io/badge/License-MIT-yellow)

`px4nmpc` is a simple ROS 2 NMPC controller for PX4 quadrotors.
It uses CasADi + ACADOS to generate solver code offline, and runs as a pure C++ ROS 2 node at runtime.

The current implementation is designed for a standard Quad-X airframe with 4 motors, and has been verified in `PX4 SITL + gz_x500`.

# Features

- Nonlinear MPC for PX4 multicopters
- ACADOS + CasADi offline code generation
- Pure C++ ROS 2 runtime node
- Direct motor control output through `ActuatorMotors`
- Internal optimization in physical motor thrust, final output mapped to `0~1` throttle
- Built-in offboard flight state machine
- Hover when no trajectory is available
- Track reference trajectory from `px4_msgs::msg::TrajectorySetpoint`

# Build

## 1. Clone into your ROS 2 workspace

```bash
mkdir -p ~/px4nmpc_ws/src
cd ~/px4nmpc_ws/src
git clone https://github.com/SWUST-ICAA/px4nmpc.git
```

## 2. Generate ACADOS solver code

Run inside the package directory:

```bash
cd ~/px4nmpc_ws/src/px4nmpc
python3 scripts/generate_solver.py
```

## 3. Build the ROS 2 workspace

Run in the workspace root:

```bash
cd ~/px4nmpc_ws
colcon build --packages-select px4nmpc --cmake-args -DCMAKE_BUILD_TYPE=Release
```

## 4. Source the environment

```bash
source ~/px4nmpc_ws/install/setup.bash
```

# Usage

## 1. Start PX4 SITL

First start the Micro XRCE-DDS agent:

```bash
MicroXRCEAgent udp4 -p 8888
```
And start the SITL

```bash
cd ~/YourPath/PX4-Autopilot
make px4_sitl gz_x500
```

Then wait for the QGC to connect.

## 2. Start the controller node

In another terminal:

```bash
ros2 launch px4nmpc px4nmpc.launch.py
```

## 3. Flight process

After launch:

1. The node switches the vehicle to `OFFBOARD`
2. The node waits for manual arming
3. After arming, the vehicle takes off to the configured height
4. The node publishes a planner start signal
5. If trajectory data is received, the vehicle starts tracking
6. If no trajectory is received, the vehicle keeps hovering
7. If the vehicle leaves `OFFBOARD`, the node exits

# Topics

## Subscribed topics

- `/fmu/out/vehicle_odometry`
- `/fmu/out/vehicle_status_v1`
- `reference/trajectory_setpoint`

## Published topics

- `/fmu/in/offboard_control_mode`
- `/fmu/in/actuator_motors`
- `/fmu/in/vehicle_thrust_setpoint`
- `/fmu/in/vehicle_command`
- `planner/start`

# Parameters

Main parameters are in [config/quad_x.yaml](config/quad_x.yaml).

Important groups:

- `controller`: control rate and horizon
- `mission`: takeoff height and trajectory timeout
- `vehicle`: mass, inertia, arm length, yaw moment coefficient
- `motors`: maximum thrust and thrust-to-throttle mapping
- `weights`: NMPC cost weights
- `limits`: body rate limits

# Notes

- The controller currently targets Quad-X only
- The current reference input is directly copied across the prediction horizon
- The runtime node uses physical motor thrust internally and only performs throttle normalization at the final actuator output
- The current setup is verified in simulation first, and is structured for later migration to real hardware and multi-vehicle use

# License

This project is licensed under the MIT License.

If you think this project is useful, please give us a star ⭐
