# BVP Navigation

A ROS 2 package for 2D navigation and frontier-based exploration based on Boundary Value Problems (BVPs) over occupancy grids.

This project builds a potential field directly from a grid map, follows the negative gradient of that field, and updates the navigation domain with short-lived obstacles extracted from live laser scans. The package currently provides:

- A goal-driven navigation node for point-to-point motion on a known or SLAM-provided map.
- An exploration node that treats unknown cells as attractors and drives the robot toward reachable frontiers.


## Introduction

The core idea of this package is to represent navigation as a scalar potential defined on a 2D occupancy grid:

- Free cells belong to the solution domain.
- Occupied cells act as obstacles.
- Goal cells, or unknown cells during exploration, define the attractive set.
- The robot command is generated from the negative gradient of the solved field.

Unlike purely local reactive methods, the field is computed over the entire available map. Unlike a graph planner followed by a local controller, the controller here directly follows the interpolated gradient of the potential.

The package is structured for use with ROS 2 maps and TF, and augments the static map with recent laser observations before solving the BVP.

## Boundary Value Problem (BVP)

The Boundary Value Problem used in this package is:

$$
\begin{cases}
\nabla^2 U(q) + \epsilon \vec{v} \cdot \nabla U(q) - \beta(q)^2 U(q) = 0, & q \in \Omega; \\[4pt]
U(q) = -1, & q \in \partial \Omega_g; \\[4pt]

U(q) = 0, & q \in \partial \Omega_o.
\end{cases}
$$

with $q = (x,y)$, $\Omega$ is the navigable region, $\partial \Omega_g$ is the goal regions, $\partial \Omega_o$ is the obstacle regions and $\vec{v} = [\cos(\theta), \sin(\theta)]$.

- With $\epsilon = 0$ and $\beta^2 = 0$, the equation reduces to Laplace Equation.

- With $\epsilon \neq 0$ and $\beta^2 = 0$, the BVP reduces to oriented BVP.

- With $\epsilon = 0$ and $\beta^2 \neq 0$, the equation reduces to Homogeneous Screened Poisson (HSP).

## Features

- BVP-based potential field solver implemented in C++ with Eigen sparse linear algebra.
- Runtime solver selection in `navigation` (`One-shot` direct solve or iterative `Gauss-Seidel`).
- Bilinear interpolation of the field gradient for smoother motion between grid cells.
- Dynamic obstacle insertion from LaserScan data with configurable expiration time.
- Goal-based navigation through the `navigation` executable.
- Frontier-style exploration through the `exploration` executable.

## Repository Layout

```text
bvp_navigation/
├── .rviz2/
│   └── base_full.rviz            # RViz configuration used by the launch files
├── config/                       # parameter sets (one block per node)
│   ├── Laplace.yaml              # default
│   ├── HSP.yaml
│   ├── oriented.yaml
│   └── best.yaml
├── include/bvp_navigation/
│   ├── grid_utils.hpp            # working grid, scan fusion, OccupancyGrid conversion
│   ├── potential_field_solver.hpp
│   └── utils.hpp
├── launch/
│   ├── sim_slam_navigation.launch.py   # Gazebo + SLAM Toolbox + RViz + navigation
│   └── sim_slam_exploration.launch.py  # Gazebo + SLAM Toolbox + RViz + exploration
├── models/                       # Gazebo worlds and maps (office, office2, office3, pillar, ...)
├── src/
│   ├── exploration.cpp
│   ├── navigation.cpp
│   └── potential_field_solver.cpp
├── test/
│   ├── maps/                     # map1.bmp, map2.bmp, map3.bmp
│   ├── reference/                # reference field values used by test_solver
│   ├── results/                  # experiment outputs (not versioned)
│   ├── test_solver.cpp           # automated solver tests (gtest)
│   ├── map_loader.hpp
│   ├── testes.cpp                # manual solver run on a .bmp map (executable `teste`)
│   ├── testes2.cpp               # manual solver run on a ROS .yaml/.pgm map (executable `teste2`)
│   ├── plot_potential_fields.py  # plots the field written by `teste`
│   ├── plot_navegacao.py         # plots a robot trajectory over a map
│   └── plot_mosaico.py           # mosaic of trajectories for several methods
├── editor_mapa_retangulos.py     # simple editor of rectangular walls for Gazebo worlds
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

The controller computes the desired commanded velocities from the negative potential gradient field as:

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

$V_{max}$ and $W_{max}$ are the the maximum linear and angular velocities, $d$ is the distance from the robot to desired position, $\theta_e$ is the angular error between the robot direction and the descented gradient. 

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


Controller equations:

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

## Build

This is an `ament_cmake` package.

### Dependencies

The package depends on:

- ROS 2 (developed on Humble)
- `rclcpp`
- `geometry_msgs`
- `nav_msgs`
- `sensor_msgs`
- `std_srvs`
- `tf2`
- `tf2_ros`
- `tf2_geometry_msgs`
- Eigen3
- OpenCV (only for the test programs)
- For the simulation launch files: Gazebo Classic (`gazebo_ros`), `turtlebot3_gazebo`, `slam_toolbox` and `rviz2`
- For the plot scripts: Python 3 with NumPy, Matplotlib, PyYAML and Pillow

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

## License

This project is distributed under the Apache-2.0 license. See `LICENSE` for details.
