# px4nmpc
![Group](https://img.shields.io/badge/Group-SWUST--ICAA-success)
![License](https://img.shields.io/badge/License-MIT-yellow)

`px4nmpc` is a lightweight ROS 2 NMPC controller for PX4 quadrotors.
It uses CasADi + ACADOS for offline solver generation and runs as a pure C++ ROS 2 node at runtime.

The current implementation targets a standard Quad-X airframe with 4 motors and has been verified in `PX4 SITL + gz_x500`.

# Features

- Nonlinear MPC for PX4 multicopters
- ACADOS + CasADi offline code generation
- Pure C++ ROS 2 runtime node
- Direct motor control output through `ActuatorMotors`
- Internal optimization in physical motor thrust, final output mapped to `0~1` throttle
- Built-in offboard flight state machine
- Hover when no trajectory is available
- Track an `N+1` low-level reference horizon from `px4nmpc::msg::ReferenceTrajectory`
- Shift warm start using the previous optimal motor-thrust sequence
- Built-in Python planner with `circle`, `figure_eight`, `tilted_circle`, and `tilted_figure_eight`

# Install

Install `acados` and its Python interface first.

The example below follows the official `acados` installation workflow on Linux / WSL.

```bash
sudo apt-get update
sudo apt-get install -y git cmake build-essential python3-pip python3-venv
```

Clone and build `acados`:

```bash
cd ~
git clone https://github.com/acados/acados.git
cd acados
git submodule update --recursive --init

mkdir -p build
cd build
cmake -DACADOS_WITH_QPOASES=ON ..
make install -j4
```

Install CasADi and the Python interface:

```bash
python3 -m venv ~/acados_env
source ~/acados_env/bin/activate
pip install --upgrade pip
pip install casadi
pip install -e ~/acados/interfaces/acados_template
```

Export the required environment variables:

```bash
export LD_LIBRARY_PATH=$LD_LIBRARY_PATH:$HOME/acados/lib
export ACADOS_SOURCE_DIR=$HOME/acados
```

You can add the two `export` lines above to your `.bashrc` or `.zshrc`.

# Clone + Build

## 1. Clone the repositories into your ROS 2 workspace

```bash
mkdir -p ~/px4nmpc_ws/src
cd ~/px4nmpc_ws/src
git clone https://github.com/PX4/px4_msgs.git
git clone https://github.com/SWUST-ICAA/px4nmpc.git
```

## 2. Generate ACADOS solver code

```bash
cd ~/px4nmpc_ws/src/px4nmpc
python3 scripts/generate_solver.py
```

Important:

- Re-run `python3 scripts/generate_solver.py` whenever you change parameters that are used in `scripts/quad_x_model.py`
- This mainly includes `controller.steps`, `controller.prediction_horizon_s`, `vehicle.mass_kg`, `vehicle.gravity`, `vehicle.arm_length_m`, `vehicle.inertia.*`, `vehicle.yaw_moment_coeff`, `motors.max_total_thrust_n`, and any other model, constraint, or solver-setting parameters used in the Python model file
- Runtime-only parameters such as `controller.rate_hz`, `mission.*`, and `motors.thrust_model_factor` do not require ACADOS C code regeneration

## 3. Build the ROS 2 workspace

Build `px4_msgs` and `px4nmpc` in the same workspace:

```bash
cd ~/px4nmpc_ws
colcon build --packages-select px4_msgs px4nmpc --cmake-args -DCMAKE_BUILD_TYPE=Release
```

## 4. Source the environment

```bash
source ~/acados_env/bin/activate
source ~/px4nmpc_ws/install/setup.bash
```

# Usage

## 1. Start PX4 SITL

First, start the Micro XRCE-DDS agent:

```bash
MicroXRCEAgent udp4 -p 8888
```

Then start PX4 SITL:

```bash
cd ~/YourPath/PX4-Autopilot
make px4_sitl gz_x500
```

Wait until QGroundControl is connected.

## 2. Start the controller + planner

In another terminal:

```bash
ros2 launch px4nmpc px4nmpc.launch.py
```

The launch file starts both:

- `px4nmpc_node`
- `trajectory_planner_node`

## 3. Flight process

After the node is launched:

1. The node switches the vehicle to `OFFBOARD`
2. The node waits for `manual arming`
3. After arming, the vehicle takes off to the configured height
4. The node publishes a planner start signal
5. The planner uses the current vehicle position to initialize the trajectory start and then starts publishing an `N+1` low-level horizon on `reference/trajectory`
6. If trajectory data is received, the vehicle starts tracking
7. If no trajectory is received, the vehicle keeps hovering
8. If the vehicle leaves `OFFBOARD`, the node exits

The planner publishes:

- `position_ned`
- `velocity_ned`
- `acceleration_ned`
- `q_body_to_ned`
- `body_rates_frd`
- `u_ref`

for every horizon point.

## 4. Planner trajectory selection

Planner parameters are in [config/planner.yaml](config/planner.yaml).

Supported `planner.trajectory_type` values:

- `circle`
- `figure_eight`
- `tilted_circle`
- `tilted_figure_eight`

Key planner parameters:

- `planner.radius`: circle radius in meters, used by `circle` and `tilted_circle`
- `planner.speed`: circle speed in m/s, used by `circle` and `tilted_circle`
- `planner.period_s`: Lissajous period in seconds, used by `figure_eight` and `tilted_figure_eight`
- `planner.lissajous_x_amplitude_m`: Lissajous x amplitude in meters
- `planner.lissajous_y_amplitude_m`: Lissajous y amplitude in meters
- `planner.base_height_ned`: fallback altitude for horizontal trajectories before runtime start alignment
- `planner.tilt_angle_deg`: tilt angle in degrees used by `tilted_circle` and `tilted_figure_eight`
- `planner.yaw_mode`: `track_velocity` or `fixed`

The configuration layer uses degrees for `planner.tilt_angle_deg`. The planner converts this to radians internally before calling the trajectory math helpers.
When `planner/start` is received, the planner initializes the active trajectory start from the current vehicle position instead of using a fixed `center_ned` parameter.
When `planner.yaw_mode: fixed`, the planner also locks the current vehicle yaw at the `planner/start` instant and keeps that yaw for the full published horizon.
The `figure_eight` trajectory names are kept for compatibility, but they now generate Lissajous references. Circle trajectories remain constant-speed. Lissajous trajectories use `period_s` instead of `speed`.

The planner publish rate is intentionally lower than the controller rate.

## 5. SITL operator checklist

1. Confirm the vehicle reaches takeoff hover.
2. Confirm `planner/start` is published once after takeoff.
3. Confirm `reference/trajectory` is being published continuously.
4. Confirm the controller enters tracking.
5. Confirm timeout returns the vehicle to hover.

# Topics

## Subscribed topics

- `/fmu/out/vehicle_odometry`
- `/fmu/out/vehicle_status_v1`
- `reference/trajectory`

## Published topics

- `/fmu/in/offboard_control_mode`
- `/fmu/in/actuator_motors`
- `/fmu/in/vehicle_thrust_setpoint`
- `/fmu/in/vehicle_command`

## Internal coordination topics

- `planner/start`
- `reference/trajectory`

# Parameters

Main parameters are in [config/quad_x.yaml](config/quad_x.yaml).
Planner parameters are in [config/planner.yaml](config/planner.yaml).

Important groups:

- `controller`: control rate and horizon
- `mission`: takeoff height and trajectory timeout
- `vehicle`: mass, inertia, arm length, yaw moment coefficient
- `motors`: maximum thrust and thrust-to-throttle mapping
- `weights`: NMPC cost weights
- `planner`: trajectory type, geometry, and publish rate

# Notes

- The controller currently targets Quad-X only
- The controller keeps the existing PX4 `/fmu/in/*` direct interface and `NED/FRD` convention
- The planner publishes a full-state low-level horizon instead of a single setpoint
- The runtime node uses physical motor thrust internally and only performs throttle normalization at the final actuator output
- The current setup is verified in simulation first, and is structured for later migration to real hardware and multi-vehicle use

# License

This project is licensed under the MIT License.

If you think this project is useful, please give us a star ⭐
