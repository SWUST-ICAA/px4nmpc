# px4nmpc
Nonlinear Model Predictive Control for PX4 Quadrotors Using the ACADOS

## Generate solver code

Run this before building the ROS 2 package:

```bash
python3 scripts/generate_solver.py
```

## Build

From the workspace root:

```bash
colcon build --packages-select px4nmpc --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo
```
