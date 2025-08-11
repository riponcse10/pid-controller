# Function Reference - Quick Lookup Guide

This document provides a quick reference for all public APIs, functions, and methods in the PID controller project.

## Controller2D Class Methods

| Method | Parameters | Returns | Description |
|--------|------------|---------|-------------|
| `__init__()` | `waypoints: list` | None | Initialize controller with waypoints |
| `update_values()` | `x, y, yaw, speed, timestamp, frame` | None | Update current vehicle state |
| `update_desired_speed()` | None | None | Calculate desired speed from closest waypoint |
| `update_waypoints()` | `new_waypoints: list` | None | Update waypoint path |
| `get_commands()` | None | `(throttle, steer, brake)` | Get current control commands |
| `set_throttle()` | `input_throttle: float` | None | Set throttle [0,1] |
| `set_steer()` | `input_steer_in_rad: float` | None | Set steering angle (radians) |
| `set_brake()` | `input_brake: float` | None | Set brake [0,1] |
| `update_controls()` | None | None | Main PID control computation |

## Module 7 Utility Functions

| Function | Parameters | Returns | Description |
|----------|------------|---------|-------------|
| `make_carla_settings()` | `args` | `CarlaSettings` | Create CARLA simulation settings |
| `get_current_pose()` | `measurement` | `(x, y, yaw)` | Extract pose from CARLA measurements |
| `get_start_pos()` | `scene` | `(x, y, yaw)` | Get starting position from scene |
| `send_control_command()` | `client, throttle, steer, brake, hand_brake=False, reverse=False` | None | Send control to CARLA client |
| `create_controller_output_dir()` | `output_folder: str` | None | Create output directory |
| `store_trajectory_plot()` | `graph, fname: str` | None | Save trajectory plot |
| `write_trajectory_file()` | `x_list, y_list, v_list, t_list` | None | Write trajectory to CSV |

## Timer Class Methods

| Method | Parameters | Returns | Description |
|--------|------------|---------|-------------|
| `__init__()` | `period: float` | None | Initialize timer with period |
| `tick()` | None | None | Increment step counter |
| `has_exceeded_lap_period()` | None | `bool` | Check if period exceeded |
| `lap()` | None | None | Reset lap timer |
| `ticks_per_second()` | None | `float` | Get current tick rate (FPS) |
| `elapsed_seconds_since_lap()` | None | `float` | Get elapsed time since lap |

## CUtils Class Methods

| Method | Parameters | Returns | Description |
|--------|------------|---------|-------------|
| `__init__()` | None | None | Initialize utility class |
| `create_var()` | `var_name: str, value` | None | Create persistent variable |

## Grading Functions

| Function | Parameters | Returns | Description |
|----------|------------|---------|-------------|
| `l2_squared()` | `v: array, w: array` | `array` | Compute squared L2 distances |
| `grade()` | `waypoints: array, solution: array, visualize=False` | `dict` | Evaluate controller performance |

## Quick Usage Patterns

### Basic Controller Setup
```python
from controller2d import Controller2D

# Define waypoints: [x, y, speed]
waypoints = [[0, 0, 5], [10, 0, 8], [20, 5, 6]]

# Initialize controller
controller = Controller2D(waypoints)
```

### Main Control Loop
```python
# Update vehicle state
controller.update_values(x, y, yaw, speed, timestamp, frame)

# Compute controls
controller.update_controls()

# Get commands
throttle, steer, brake = controller.get_commands()
```

### CARLA Integration
```python
import module_7

# Setup CARLA
settings = module_7.make_carla_settings(args)

# In simulation loop:
x, y, yaw = module_7.get_current_pose(measurements)
module_7.send_control_command(client, throttle, steer, brake)
```

### Performance Evaluation
```python
from grade_c1m7 import grade

results = grade(waypoints, solution, visualize=True)
print(f"Test passed: {results['pass_fail']}")
```

### Persistent Variables
```python
# In Controller2D.update_controls():
self.vars.create_var('speed_error', 0.0)
self.vars.speed_error = desired_speed - current_speed
```

## Common Parameter Ranges

| Parameter | Range | Units | Description |
|-----------|-------|-------|-------------|
| `throttle` | [0, 1] | fraction | Throttle command |
| `brake` | [0, 1] | fraction | Brake command |
| `steer` | [-1, 1] | normalized | Steering command |
| `steer_rad` | [-1.22, 1.22] | radians | Steering angle |
| `speed` | [0, ∞] | m/s | Vehicle speed |
| `yaw` | [-π, π] | radians | Vehicle heading |
| `position` | (-∞, ∞) | meters | X, Y coordinates |

## Controller Parameters

| Parameter | Default | Description |
|-----------|---------|-------------|
| `kp` | 1.0 | PID proportional gain |
| `ki` | 0.3 | PID integral gain |
| `kd` | 0.01 | PID derivative gain |
| `K_e` | 0.3 | Stanley controller cross-track gain |

## File I/O Formats

### Waypoints Format
```
x0, y0, v0
x1, y1, v1
...
```

### Trajectory Output Format
```
x, y, v, t
```

### Configuration File (options.cfg)
```ini
[simulation]
weather_id = 1
quality_level = Low
```