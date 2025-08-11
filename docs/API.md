### Public API Reference

This document describes the public modules, classes, and functions exposed by this repository, with concise usage and examples.

---

## Module: `controller2d`

### Class: `Controller2D`
2D longitudinal and lateral controller combining a PID speed controller and a Stanley lateral controller. Designed to track a list of waypoints of the form `[x, y, v_desired]`.

Constructor
- `Controller2D(waypoints: list[list[float, float, float]])`
  - Initializes internal state and sets the initial waypoint list.

Properties (private, access via methods)
- `_waypoints`: Active waypoint list `[x, y, v]`
- `_desired_speed`: Last computed reference speed from nearest waypoint

Methods
- `update_values(x: float, y: float, yaw: float, speed: float, timestamp: float, frame: int) -> None`
  - Update the vehicle’s current state. Must be called before `update_controls`.
  - Sets an internal flag once a first non-zero `frame` has been received, enabling the control loop.

- `update_desired_speed() -> None`
  - Computes the reference speed based on the closest waypoint to the current position.

- `update_waypoints(new_waypoints: list[list[float, float, float]]) -> None`
  - Replace the active waypoint sequence.

- `get_commands() -> tuple[float, float, float]`
  - Returns `(throttle, steer, brake)` last computed by `update_controls`.
  - Throttle, brake in [0,1]; steer is clamped internally to [-1,1] after converting from radians.

- `set_throttle(input_throttle: float) -> None`
- `set_steer(input_steer_in_rad: float) -> None`
- `set_brake(input_brake: float) -> None`
  - Directly set actuation outputs with safe clamping.

- `update_controls() -> None`
  - Runs one control iteration using internal state and waypoints.
  - Longitudinal: PID with gains `kp=1.0, ki≈0.2–0.3, kd=0.01`, smooths acceleration using `tanh`, and rate-limits throttle increase.
  - Lateral: Stanley method combining heading error and crosstrack term. Output clamped to ±1.22 rad then converted to steer range.

Example
```python
from controller2d import Controller2D

# Waypoints: [x, y, v_desired]
wps = [
  [0.0, 0.0, 5.0],
  [10.0, 0.0, 5.0],
  [20.0, 1.0, 6.0],
]
ctrl = Controller2D(wps)

# feed state each tick
ctrl.update_values(x=0.3, y=0.1, yaw=0.02, speed=0.0, timestamp=0.1, frame=1)
ctrl.update_controls()
throttle, steer, brake = ctrl.get_commands()
```

Notes
- Ensure timestamps are monotonic so integral/derivative terms are well-posed.
- The lateral controller divides by speed; avoid strictly zero speed or add a small epsilon.

---

## Module: `module_7`

Assessment client that connects to a CARLA server, loads waypoints from `racetrack_waypoints.txt`, and runs `Controller2D` to follow the path. Saves plots and a `controller_output/trajectory.txt` for grading.

Constants
- `ITER_FOR_SIM_TIMESTEP`, `WAIT_TIME_BEFORE_START`, `TOTAL_RUN_TIME`, etc.
- `WAYPOINTS_FILENAME`, `INTERP_*` path interpolation tuning
- `CONTROLLER_OUTPUT_FOLDER`: output directory

Functions
- `make_carla_settings(args) -> CarlaSettings`
  - Compose a CARLA settings object using script-level constants and CLI `args`.

- `class Timer(period: float)`
  - `tick()`
  - `has_exceeded_lap_period() -> bool`
  - `lap()`
  - `ticks_per_second() -> float`
  - `elapsed_seconds_since_lap() -> float`

- `get_current_pose(measurement) -> tuple[float, float, float]`
  - Extracts `(x, y, yaw)` from CARLA measurement.

- `get_start_pos(scene) -> tuple[float, float, float]`
  - Extracts player spawn `(x, y, yaw)`.

- `send_control_command(client, throttle: float, steer: float, brake: float, hand_brake=False, reverse=False) -> None`
  - Sends clamped actuation to CARLA.

- `create_controller_output_dir(output_folder: str) -> None`
- `store_trajectory_plot(graph, fname: str) -> None`
- `write_trajectory_file(x_list, y_list, v_list, t_list) -> None`
  - Utilities for output artifacts.

- `exec_waypoint_nav_demo(args) -> None`
  - Main loop: loads waypoints, interpolates path, runs control, live-plots, writes outputs.

- `main() -> None`
  - CLI entrypoint. Useful flags:
    - `--host HOST`, `--port PORT`, `-q {Low, Epic}`

Example: run client
```bash
python3 module_7.py --host localhost --port 2000 -q Low
```

---

## Module: `grade_c1m7`

Utilities to compare a solution trajectory against waypoints and visualize results.

Functions
- `l2_squared(v: np.ndarray, w: np.ndarray) -> np.ndarray`
  - Returns the pairwise squared distance matrix between 1D vectors `v` and `w`.

- `grade(waypoints: np.ndarray, solution: np.ndarray, visualize: bool=False) -> dict`
  - Inputs:
    - `waypoints`: Nx3 matrix `[x, y, v]`
    - `solution`: Mx4 matrix `[x, y, v, t]`
  - Returns a dictionary with distances, indices, matched speeds, and pass/fail based on thresholds.

- `display_path(results: dict) -> None`
  - Generates two plots: path with tolerance circles, and speed profiles with tolerance bounds.

Example: grade a trajectory
```bash
python3 grade_c1m7.py racetrack_waypoints.txt controller_output/trajectory.txt
```

---

## Module: `cutils`

### Class: `CUtils`
Helper class for creating persistent variables on an object used by the controller across iterations.

Methods
- `create_var(var_name: str, value: Any) -> None`
  - Creates `self.var_name = value` only if it does not already exist. Subsequent calls leave the existing value untouched.

Example
```python
from cutils import CUtils

vars = CUtils()
vars.create_var('integral_error_previous', 0.0)
# later
vars.integral_error_previous += 0.1
```

---

## Data: `racetrack_waypoints.txt`

- CSV of waypoints with rows `[x, y, v_desired]`.
- Used by `module_7.exec_waypoint_nav_demo` and the grader.

---

## Configuration: `options.cfg`

Section `[Demo Parameters]`
- `live_plotting`: `true|false` to enable/disable live plots
- `live_plotting_period`: refresh period in seconds (0 for every iteration)

---

## Notes and Best Practices
- When integrating `Controller2D`, call `update_values` every simulation tick before `update_controls`.
- Avoid zero forward speed when computing the lateral term; use a small epsilon if necessary.
- The controller prints diagnostic values in `controller2d.py`. You may remove or adjust prints for production use.