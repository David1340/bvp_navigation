# BVP Navigation

A ROS 2 package for 2D navigation and frontier-seeking exploration based on Boundary Value Problems (BVPs) over occupancy grids.

This project builds a potential field directly from a grid map, follows the negative gradient of that field, and updates the navigation domain with short-lived obstacles extracted from live laser scans. The package currently provides:

- A goal-driven navigation node for point-to-point motion on a known or SLAM-provided map.
- An exploration node that treats unknown cells as attractors and drives the robot toward reachable frontiers.
- A standalone test executable for solving the field offline from a bitmap map.
- A Python visualization script for inspecting the potential field and the resulting path.

## Introduction

The core idea of this package is to represent navigation as a scalar potential defined on a 2D occupancy grid:

- Free cells belong to the solution domain.
- Occupied cells act as obstacles.
- Goal cells, or unknown cells during exploration, define the attractive set.
- The robot command is generated from the negative gradient of the solved field.

Unlike purely local reactive methods, the field is computed over the entire available map. Unlike a graph planner followed by a local controller, the controller here directly follows the interpolated gradient of the potential.

The package is structured for use with ROS 2 maps and TF, and augments the static map with recent laser observations before solving the BVP.

## Features

- BVP-based potential field solver implemented in C++ with Eigen sparse linear algebra.
- Runtime solver selection in `navigation` (`One-shot` direct solve or iterative `Gauss-Seidel`).
- Bilinear interpolation of the field gradient for smoother motion between grid cells.
- Dynamic obstacle insertion from LaserScan data with configurable expiration time.
- Goal-based navigation through the `navigation` executable.
- Frontier-style exploration through the `exploration` executable.
- Offline test workflow from image maps through the `teste` executable.
- Python plotting utility to visualize the solved potential and vector field.

## Repository Layout

```text
bvp_navigation/
├── config/
│   ├── HSP.yaml
│   └── Laplace.yaml
├── include/bvp_navigation/
│   ├── potential_field_solver.hpp
│   └── utils.hpp
├── src/
│   ├── exploration.cpp
│   ├── navigation.cpp
│   └── potential_field_solver.cpp
├── test/
│   ├── maps/
│   ├── results/
│   ├── plot.py
│   └── testes.cpp
├── CMakeLists.txt
├── package.xml
└── README.md
```

## Core Components

### `navigation`

The navigation node subscribes to:

- `map` (`nav_msgs/msg/OccupancyGrid`)
- `scan` (`sensor_msgs/msg/LaserScan`)
- `goal_pose` (`geometry_msgs/msg/PoseStamped`)
- TF from `map` to the laser frame and to `base_link`

It publishes:

- `cmd_vel` (`geometry_msgs/msg/Twist`)

Behavior summary:

1. Receive a goal in world coordinates.
2. Convert the goal into grid coordinates.
3. Fuse the SLAM map with recent scan obstacles.
4. Solve the BVP over the resulting grid.
5. Evaluate the bilinear gradient at the robot pose.
6. Convert gradient direction into linear and angular velocity commands.

Controller equations:

Let the robot pose in the map frame be:

$$
\mathbf{p} = [x, y, \psi]
$$

and let the interpolated gradient of the potential at the robot position be:

$$
\mathbf{g} = [g_x, g_y]
$$

The controller computes the desired heading from the negative potential gradient field as:

$$
θ_d = atan2(g_y, g_x)
$$

and the heading error as:

$$
θ_e = θ_d - ψ
$$

For goal-driven navigation, the distance to the goal is:

$$
d = \sqrt{(x - x_g)^2 + (y - y_g)^2}
$$

If the gradient is null, the node publishes:

$$
v_x = 0, \quad \omega_z = 0
$$

If the robot is still farther than the stopping threshold:

$$
d > 1.1\,\text{resolution}
$$

the commanded velocities are:

$$
v_x = V_{\max} \tanh(k_v d) \exp\left(-(3θ_e)^4\right)
$$

$$
\omega_z = W_{\max} \tanh(k_w θ_e)
$$

with the current hard-coded gains:

$$
k_v = 2, \quad k_w = 1
$$

Otherwise, when the robot is close enough to the goal, the node stops:

$$
v_x = 0, \quad \omega_z = 0
$$

The remaining twist components are always set to zero:

$$
v_y = v_z = \omega_x = \omega_y = 0
$$

### `exploration`

The exploration node subscribes to:

- `map` (`nav_msgs/msg/OccupancyGrid`)
- `scan` (`sensor_msgs/msg/LaserScan`)
- TF from `map` to the laser frame and to `base_link`

It publishes:

- `cmd_vel` (`geometry_msgs/msg/Twist`)

Behavior summary:

1. Treat unknown cells from the occupancy grid as destination cells.
2. Insert recent scan-based obstacles into the domain.
3. Solve the BVP toward reachable unknown regions.
4. Command the robot along the interpolated negative gradient.

This node is intended as an exploration primitive, not a complete exploration stack with task allocation, recovery behaviors, or map coverage bookkeeping.

Controller equations:

The exploration node uses the same gradient-direction computation:

$$
θ_d = atan2(g_y, g_x)
$$

$$
θ_e = θ_d - ψ
$$

If the interpolated gradient is null, the node publishes:

$$
v_x = 0, \quad \omega_z = 0
$$

Otherwise, the current implementation commands:

$$
v_x = V_{\max} \exp\left(-(3θ_e)^4\right)
$$

$$
\omega_z = W_{\max} \tanh(k_w θ_e)
$$

with:

$$
k_w = 1
$$

Unlike the goal-driven controller, this exploration controller does not currently scale the linear speed by distance to a specific target point. It only reduces forward speed as angular misalignment grows.

The remaining twist components are always set to zero:

$$
v_y = v_z = \omega_x = \omega_y = 0
$$

### `teste`

The offline test executable:

- Loads a bitmap map from `test/maps/`.
- Optionally edits the map directly in code.
- Solves the potential field.
- Saves `potencial.csv` and `mapa.csv` into `test/results/`.

This is the fastest way to inspect solver behavior without launching a full ROS 2 system.

### `plot.py`

The plotting utility:

- Loads the CSV outputs from `test/results/`.
- Computes a vector field from the solved potential.
- Reconstructs a path by following the bilinear gradient.
- Displays the result interactively or saves a PNG when running headless.

## Build

This is an `ament_cmake` package.

### Dependencies

The package depends on:

- ROS 2
- `rclcpp`
- `geometry_msgs`
- `nav_msgs`
- `sensor_msgs`
- `tf2`
- `tf2_ros`
- `tf2_geometry_msgs`
- Eigen3
- OpenCV
- Python 3 with NumPy and Matplotlib for plotting

### Colcon build

From the workspace root:

```bash
colcon build --symlink-install
source install/setup.bash
```

If dependencies are not installed yet, a typical ROS 2 workspace setup is:

```bash
rosdep install -r -y --from-paths src --ignore-src
```

## Running

### Goal-driven navigation

Run the node:

```bash
source install/setup.bash
ros2 run bvp_navigation navigation
```

Run with one of the packaged parameter files:

```bash
source install/setup.bash
ros2 run bvp_navigation navigation --ros-args --params-file src/bvp_navigation/config/HSP.yaml
```

Then publish a goal to `goal_pose` from RViz or from the terminal.

### Exploration

Run the node:

```bash
source install/setup.bash
ros2 run bvp_navigation exploration
```

Run with one of the packaged parameter files:

```bash
source install/setup.bash
ros2 run bvp_navigation exploration --ros-args --params-file src/bvp_navigation/config/HSP.yaml
```

### Offline solver test

Build and run:

```bash
colcon build --symlink-install
./build/bvp_navigation/teste
```

Or, if the target is installed in your environment:

```bash
source install/setup.bash
ros2 run bvp_navigation teste
```

### Plot the potential field

After generating the CSV files:

```bash
python3 src/bvp_navigation/test/plot.py
```

In a headless environment, the script saves:

- `src/bvp_navigation/test/results/potential_field.png`

## Configuration

The package currently exposes the following runtime parameters in both motion nodes:

- `linear_max_velocity`: maximum forward speed.
- `angular_max_velocity`: maximum angular speed.
- `constant_k`: scalar gain passed to the BVP solver.
- `time_scan_expiration`: lifetime, in seconds, of scan-derived obstacles.
- `theta`: preferred directional bias angle for anisotropic formulations.
- `ep`: anisotropy strength.

The `navigation` node also supports runtime solver selection:

- `solver_type`: selects the field solver strategy.

Supported values:

- `One-shot`: solves the field in a direct one-shot sparse system solve.
- `Gauss-Seidel`: uses iterative updates and can reuse the previous field as initialization.

When `solver_type` is `Gauss-Seidel`, these parameters are available:

- `gs_max_time_s`: maximum time budget (seconds) spent per potential-field update cycle.
- `gs_iter_chunk`: number of Gauss-Seidel iterations per internal call chunk.
- `gs_tol`: convergence tolerance used in each chunk call.

Practical behavior for `Gauss-Seidel`:

- The node keeps calling the solver in chunks until convergence or until `gs_max_time_s` is reached.
- If convergence is not reached in the current cycle, it continues in the next cycle using the last `U` state.

The current config files are:

- `config/HSP.yaml`
- `config/Laplace.yaml`

Each file now includes parameter blocks for both `navigation_BVP` and `exploration_BVP`, so the same YAML can be passed directly to either executable.

These files provide alternative controller and solver parameter sets, but they are still minimal. If you want reproducible experiments, it is a good idea to version dedicated configs per robot, map source, and solver regime.

## API

### Subscribed topics

#### `navigation`

- `map`: occupancy grid used as the static planning domain.
- `scan`: live obstacle updates.
- `goal_pose`: target position in world coordinates.

#### `exploration`

- `map`: occupancy grid with unknown cells used as exploration attractors.
- `scan`: live obstacle updates.

### Published topics

- `cmd_vel`: velocity command generated from the potential field gradient.

### TF requirements

Both nodes require valid transforms involving:

- `map`
- the laser scan frame from `scan.header.frame_id`
- `base_link`

If these transforms are unavailable, the nodes will warn and skip updates.

## Method Overview

The solver operates on a binary grid where free space is part of the domain and obstacles remove cells from the traversable set. Recent scan hits are injected as temporary obstacles. The BVP is then solved over the augmented map, and the robot follows the negative gradient.

At runtime, the motion direction is computed by:

1. Converting the robot position from world coordinates to grid coordinates.
2. Sampling the field around the floating-point position.
3. Estimating local gradients at the surrounding grid points.
4. Bilinearly interpolating those gradients.
5. Turning the interpolated direction into `cmd_vel`.

This makes the controller smoother than cell-to-cell stepping while still using a grid-based field.

## Experimental Workflow

A simple offline workflow for inspecting solver behavior is:

```bash
colcon build --symlink-install && ./build/bvp_navigation/teste && python3 src/bvp_navigation/test/plot.py
```

That sequence:

1. Rebuilds the package.
2. Runs the standalone field solver.
3. Plots the generated field and reconstructed path.

## Current Limitations

- No launch files are included yet.
- No RViz configuration is packaged yet.
- The exploration behavior uses unknown cells as attractors, but it is not a full frontier manager.
- The parameter YAML files are not yet mirrored for both node names.
- There is no benchmark or regression test suite packaged around the solver.
- `package.xml` still contains a placeholder description and should be updated to match this README.

## Development Notes

If you are extending this package, the most relevant files are:

- `src/potential_field_solver.cpp` for the discrete solver and bilinear gradient evaluation.
- `src/navigation.cpp` for goal-driven motion.
- `src/exploration.cpp` for frontier-seeking motion.
- `test/testes.cpp` and `test/plot.py` for quick iteration outside ROS execution.

## Contributing

Contributions are easiest to review when they are split into one of these scopes:

- Solver changes.
- Controller changes.
- ROS integration changes.
- Testing and visualization improvements.
- Documentation and configuration cleanup.

For behavior changes, include:

- The map or scenario used.
- The parameter set used.
- A short description of the observed trajectory.
- Images or CSV outputs when possible.

## License

This project is distributed under the Apache-2.0 license. See `LICENSE` for details.
