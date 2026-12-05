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

```math
\begin{cases}
\nabla^2 U(q) + \epsilon \vec{v} \cdot \nabla U(q) - \beta(q)^2 U(q) = 0, & q \in \Omega; \\[4pt]
U(q) = -1, & q \in \partial \Omega_g; \\[4pt]
U(q) = 0, & q \in \partial \Omega_o.
\end{cases}
```

with $q = (x,y)$, $\Omega$ is the navigable region, $\partial \Omega_g$ is the goal regions, $\partial \Omega_o$ is the obstacle regions and $\vec{v} = [\cos(\theta), \sin(\theta)]$.

- With $\epsilon = 0$ and $\beta^2 = 0$, the equation reduces to Laplace Equation.

- With $\epsilon \neq 0$ and $\beta^2 = 0$, the BVP reduces to oriented BVP.

- With $\epsilon = 0$ and $\beta^2 \neq 0$, the equation reduces to Homogeneous Screened Poisson (HSP).

## Features

- BVP-based potential field solver implemented in C++ with Eigen sparse linear algebra.
- Runtime solver selection in both nodes (`One-shot` direct solve or iterative `Gauss-Seidel`).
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
- `mapa_bvp` (`nav_msgs/msg/OccupancyGrid`), if `publish_mapa_bvp` is true

Behavior summary:

1. Receive a goal in world coordinates.
2. Convert the goal into grid coordinates.
3. Fuse the SLAM map with recent scan obstacles.
4. Solve the BVP over the resulting grid.
5. Evaluate the bilinear gradient at the robot pose.
6. Convert gradient direction into linear and angular velocity commands.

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
- `mapa_bvp` (`nav_msgs/msg/OccupancyGrid`), if `publish_mapa_bvp` is true

It calls, if `experiment_service` is true:

- `/finish_experiment` (`std_srvs/srv/Trigger`)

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

The commands below are run from the workspace root, after `source install/setup.bash`.

### Simulation (Gazebo + SLAM Toolbox + RViz)

The launch files start Gazebo with a TurtleBot3, SLAM Toolbox, RViz and one of the BVP nodes:

```bash
ros2 launch bvp_navigation sim_slam_navigation.launch.py
ros2 launch bvp_navigation sim_slam_exploration.launch.py
```

Main arguments (same for both files):

| Argument | Default | Description |
|---|---|---|
| `bvp_params_file` | `config/Laplace.yaml` | Parameter file of the BVP node. |
| `world` | `models/teste.world` | Absolute path to the Gazebo world. |
| `x_pose`, `y_pose` | `0.0` | Initial robot position in Gazebo. |
| `turtlebot3_model` | `burger` | `burger`, `waffle` or `waffle_pi`. |
| `use_gui` | `true` | Start the Gazebo client. |
| `use_rviz` | `true` | Start RViz with `.rviz2/base_full.rviz`. |
| `slam_params_file` | SLAM Toolbox `mapper_params_online_async.yaml` | SLAM Toolbox parameters. |

Example with another world and formulation:

```bash
ros2 launch bvp_navigation sim_slam_navigation.launch.py \
  world:=$(ros2 pkg prefix bvp_navigation)/share/bvp_navigation/models/office.world \
  bvp_params_file:=$(ros2 pkg prefix bvp_navigation)/share/bvp_navigation/config/HSP.yaml
```

### Goal-driven navigation

Run the node alone (a map, a laser scan and TF must already be available):

```bash
ros2 run bvp_navigation navigation --ros-args --params-file src/bvp_navigation/config/Laplace.yaml
```

Then publish a goal to `goal_pose`, from RViz (2D Goal Pose) or from the terminal:

```bash
ros2 topic pub --once /goal_pose geometry_msgs/msg/PoseStamped \
  "{header: {frame_id: map}, pose: {position: {x: 2.0, y: 0.5}}}"
```

### Exploration

```bash
ros2 run bvp_navigation exploration --ros-args --params-file src/bvp_navigation/config/Laplace.yaml
```

With `experiment_service: true`, the node waits for the `/finish_experiment` service before starting.

## Tests

### Automated solver tests

```bash
colcon build --symlink-install --packages-select bvp_navigation
colcon test --packages-select bvp_navigation
colcon test-result --verbose
```

`test/test_solver.cpp` solves the field on `test/maps/map1.bmp` to `map3.bmp` with both solvers and several parameter sets (Laplace, HSP, oriented and combined, with different values of $\theta$). It checks that:

- the field satisfies the discrete equation;
- the field matches the reference values in `test/reference/field_samples.txt`;
- `Gauss-Seidel` and `One-shot` give the same field;
- `bilinearGradient` equals the negative central difference at grid nodes and interpolates between them;
- `hasReachableDestinationFromPose` detects reachable and unreachable goals.

The reference values must only be regenerated after an intentional change of the solver results:

```bash
./build/bvp_navigation/test_solver --gtest_also_run_disabled_tests \
  --gtest_filter='*DISABLED_GerarReferencia'
```

### Manual solver run

`teste` solves the field on `test/maps/map1.bmp` and writes `test/results/potencial.csv` and `test/results/mapa.csv`. It must be run from the workspace root:

```bash
./build/bvp_navigation/teste
python3 src/bvp_navigation/test/plot_potential_fields.py
```

The plot script reads `potencial.csv`. Without a display, it saves `test/results/potential_field.png`.

## Configuration

Both nodes read their parameters from a YAML file. Each file in `config/` has one block for `navigation_BVP` and one for `exploration_BVP`, so the same file can be passed to either executable.

| File | Formulation |
|---|---|
| `Laplace.yaml` | Laplace equation (default of the launch files) |
| `HSP.yaml` | Homogeneous Screened Poisson ($\beta^2 \neq 0$) |
| `oriented.yaml` | Oriented BVP ($\epsilon \neq 0$) |
| `best.yaml` | Combined BVP ($\epsilon \neq 0$ and $\beta^2 \neq 0$) |

### Parameters

Defaults are the values used when a parameter is missing from the YAML file.

| Parameter | `navigation` | `exploration` | Description |
|---|---|---|---|
| `linear_max_velocity` | 0.2457 | 0.2457 | Maximum forward speed $V_{\max}$ (m/s). |
| `angular_max_velocity` | 3.7655 | 3.7655 | Maximum angular speed $W_{\max}$ (rad/s). |
| `constant_k` | 1.0 | 1.0 | Solver constant $k = 4/(4+\beta^2)$, with $\beta^2$ in grid-cell units. $k = 1$ gives $\beta^2 = 0$. |
| `ep` | 0.0 | 0.0 | Strength $\epsilon$ of the oriented term, in grid-cell units. |
| `theta` | 0.0 | 0.0 | Direction $\theta$ of the vector $\vec{v}$ (rad). |
| `solver_type` | `Gauss-Seidel` | `One-shot` | Field solver, see below. |
| `working_grid_resolution` | 0.2 | 0.2 | Resolution (m) of the grid where the BVP is solved. If $\le 0$, the map resolution is used. |
| `time_scan_expiration` | 1.0 | 5.0 | Lifetime (s) of obstacles taken from the laser scan. |
| `trust_range` | 0.6 | 3.0 | Only scan points closer than this distance (m) are added as obstacles. |
| `threshold_gradient` | 0.0 | 0.0 | Gradient norm below which the field is considered null at the robot position. With 0, only an exactly null gradient counts. A positive value depends on the map and the formulation: the field decays by several orders of magnitude per cell in narrow corridors. |
| `publish_mapa_bvp` | true | true | Publish the grid used by the solver on `mapa_bvp`. |
| `gs_max_time_s` | 0.18 | 0.18 | `Gauss-Seidel` only: time budget (s) per field update. |
| `gs_iter_chunk` | 50 | 200 | `Gauss-Seidel` only: iterations per internal call. |
| `gs_tol` | 0.0 | 0.0 | `Gauss-Seidel` only: convergence tolerance on the mean change per cell. With 0, it stops only when no cell changes; a positive value can stop too early where the field is very small (HSP, combined BVP). |
| `reachable_check_period_s` | 1.0 | 1.0 | Period (s) of the check for a reachable destination (goal in `navigation`, unknown cell in `exploration`). |
| `experiment_service` | – | false | Call `/finish_experiment` when the exploration ends. |

Valid ranges: $0 < k \le 1$, $0 \le \epsilon < 2$, and `solver_type` equal to `One-shot` or `Gauss-Seidel`. Outside these ranges the field can have local minima, so the node logs a fatal error and exits.

### Units of `constant_k` and `ep`

The solver discretizes the BVP taking the grid spacing as one cell. The update of a free cell is

```math
U_{j,i} = k\left[\left(\tfrac14 + \tfrac{\epsilon v_y}{8}\right)U_{j+1,i} + \left(\tfrac14 - \tfrac{\epsilon v_y}{8}\right)U_{j-1,i} + \left(\tfrac14 + \tfrac{\epsilon v_x}{8}\right)U_{j,i+1} + \left(\tfrac14 - \tfrac{\epsilon v_x}{8}\right)U_{j,i-1}\right]
```

so $\beta^2$ (through $k$) and $\epsilon$ are given in grid-cell units. The values in physical units are

```math
\beta^2_{\text{m}} = \frac{\beta^2}{h^2} = \frac{4(1-k)}{k\,h^2}\ \ [\text{m}^{-2}], \qquad \epsilon_{\text{m}} = \frac{\epsilon}{h}\ \ [\text{m}^{-1}],
```

with $h$ = `working_grid_resolution` (or the map resolution, if it is larger or not set). For example, with $h = 0.2$ m, `constant_k: 0.8649` gives $\beta^2 = 0.625$ per cell, that is $15.6\ \text{m}^{-2}$, and `ep: 0.5` gives $2.5\ \text{m}^{-1}$.

Consequences:

- The same parameter file describes a different physical problem at another resolution. Report `constant_k`, `ep` and the grid resolution together.
- The range $0 \le \epsilon < 2$ keeps every coefficient $\tfrac14 \pm \epsilon v/8$ positive, which avoids local minima. It is a condition on the discrete stencil, so it holds for any resolution.

### Solvers

- `One-shot`: builds the sparse linear system of the whole grid and solves it directly (Eigen `SparseLU`).
- `Gauss-Seidel`: iterative updates. The node calls the solver in chunks of `gs_iter_chunk` iterations until it converges or `gs_max_time_s` is reached. If it has not converged, the next cycle continues from the last field.

### Behavior with null gradient

- `navigation`: every `reachable_check_period_s` (and at once when the goal changes), a search over the free cells checks whether the goal can be reached from the robot position. If not, or if the gradient norm is at most `threshold_gradient`, the robot stops and keeps the goal, waiting for a map update.
- `exploration`: the mission ends when no unknown cell is reachable, or when the gradient stays null for 10 s outside an unknown cell. The trajectory and the metrics are then written to `src/bvp_navigation/test/results/last_experiment/` (path relative to the workspace root), and `/finish_experiment` is called if `experiment_service` is true.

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
- `mapa_bvp`: grid actually used by the solver (SLAM map at `working_grid_resolution`, plus recent scan obstacles). Free cells are 0 and obstacles are 100.

### Service clients

- `/finish_experiment` (`exploration` only, if `experiment_service` is true): called once when the mission ends, so that an external experiment manager can stop the run.

### TF requirements

Both nodes require valid transforms involving:

- `map`
- the laser scan frame from `scan.header.frame_id`
- `base_link`

If these transforms are unavailable, the nodes will warn and skip updates.

## License

This project is distributed under the Apache-2.0 license. See `LICENSE` for details.
