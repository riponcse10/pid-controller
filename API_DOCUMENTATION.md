# PID Controller for CARLA Waypoint Following - API Documentation

This documentation provides comprehensive details about all public APIs, functions, and components in the PID controller project for CARLA autonomous vehicle simulation.

## Table of Contents

1. [Overview](#overview)
2. [Controller2D Class](#controller2d-class)
3. [Module 7 Utilities](#module-7-utilities)
4. [CUtils Class](#cutils-class)
5. [Grading and Evaluation](#grading-and-evaluation)
6. [Usage Examples](#usage-examples)
7. [Configuration](#configuration)

## Overview

This project implements a 2D PID controller for autonomous vehicle navigation in the CARLA simulator. The controller follows waypoints using both longitudinal (speed) and lateral (steering) control algorithms.

### Key Components:
- **Controller2D**: Main PID controller implementation
- **Module 7**: CARLA simulation interface and utilities
- **CUtils**: Utility class for persistent variable management
- **Grading System**: Performance evaluation tools

## Controller2D Class

The `Controller2D` class is the core component implementing PID control for autonomous vehicle navigation.

### Class Definition

```python
class Controller2D(object):
    def __init__(self, waypoints)
```

### Constructor

#### `__init__(self, waypoints)`

Initializes the 2D controller with the given waypoints.

**Parameters:**
- `waypoints` (list): List of waypoints in format `[[x0, y0, v0], [x1, y1, v1], ...]`
  - `x`: X position in meters
  - `y`: Y position in meters  
  - `v`: Desired speed in meters per second

**Example:**
```python
waypoints = [[0, 0, 5], [10, 0, 8], [20, 5, 6]]
controller = Controller2D(waypoints)
```

### Public Methods

#### `update_values(self, x, y, yaw, speed, timestamp, frame)`

Updates the current vehicle state information.

**Parameters:**
- `x` (float): Current X position in meters
- `y` (float): Current Y position in meters
- `yaw` (float): Current yaw angle in radians
- `speed` (float): Current forward speed in meters per second
- `timestamp` (float): Current simulation timestamp in seconds
- `frame` (int): Current simulation frame number

**Example:**
```python
controller.update_values(10.5, 2.3, 0.15, 12.5, 5.67, 150)
```

#### `update_desired_speed(self)`

Calculates and updates the desired speed based on the closest waypoint.

**Returns:** None (updates internal `_desired_speed` variable)

**Algorithm:**
- Finds the closest waypoint to the current position using Euclidean distance
- Sets desired speed to the speed value of the closest waypoint

**Example:**
```python
controller.update_desired_speed()
```

#### `update_waypoints(self, new_waypoints)`

Updates the waypoints that the controller should follow.

**Parameters:**
- `new_waypoints` (list): New list of waypoints in format `[[x, y, v], ...]`

**Example:**
```python
new_path = [[25, 10, 7], [30, 15, 5], [35, 20, 8]]
controller.update_waypoints(new_path)
```

#### `get_commands(self)`

Retrieves the current control commands.

**Returns:**
- `tuple`: (throttle, steer, brake) values
  - `throttle` (float): Throttle command [0, 1]
  - `steer` (float): Steering command [-1, 1]
  - `brake` (float): Brake command [0, 1]

**Example:**
```python
throttle, steer, brake = controller.get_commands()
print(f"Throttle: {throttle}, Steer: {steer}, Brake: {brake}")
```

#### `set_throttle(self, input_throttle)`

Sets the throttle command with bounds checking.

**Parameters:**
- `input_throttle` (float): Desired throttle value

**Behavior:**
- Clamps input to valid range [0, 1]
- Stores clamped value internally

**Example:**
```python
controller.set_throttle(0.7)  # Sets throttle to 70%
```

#### `set_steer(self, input_steer_in_rad)`

Sets the steering command with conversion from radians to normalized units.

**Parameters:**
- `input_steer_in_rad` (float): Desired steering angle in radians

**Behavior:**
- Converts radians to normalized steering range [-1, 1]
- Uses conversion factor: `180.0 / 70.0 / π`
- Clamps result to valid bounds [-1, 1]

**Example:**
```python
import math
controller.set_steer(math.radians(15))  # 15 degrees steering
```

#### `set_brake(self, input_brake)`

Sets the brake command with bounds checking.

**Parameters:**
- `input_brake` (float): Desired brake value

**Behavior:**
- Clamps input to valid range [0, 1]

**Example:**
```python
controller.set_brake(0.3)  # 30% braking
```

#### `update_controls(self)`

Main control loop that computes throttle, steering, and brake commands using PID control.

**Algorithm Overview:**

**Longitudinal Controller (Speed Control):**
- Uses PID control with parameters: `kp=1.0`, `ki=0.3`, `kd=0.01`
- Computes speed error: `error_v = v_desired - v_current`
- Applies integral and derivative terms
- Uses tanh function for smooth throttle mapping
- Implements throttle rate limiting (max increase: 0.1 per iteration)

**Lateral Controller (Steering Control):**
- Implements Stanley controller algorithm
- Computes cross-track error and heading error
- Uses gain parameter: `K_e = 0.3`
- Combines heading and cross-track error for steering command
- Limits steering output to [-1.22, 1.22] radians

**Persistent Variables:**
- `v_previous`: Previous velocity
- `t_previous`: Previous timestamp  
- `error_previous`: Previous speed error
- `integral_error_previous`: Previous integral error
- `throttle_previous`: Previous throttle command

**Example:**
```python
# In main control loop
controller.update_values(x, y, yaw, speed, timestamp, frame)
controller.update_controls()
throttle, steer, brake = controller.get_commands()
```

## Module 7 Utilities

The `module_7.py` file contains utility functions for CARLA simulation interface and trajectory management.

### Configuration Constants

```python
ITER_FOR_SIM_TIMESTEP = 10      # Iterations for timestep computation
WAIT_TIME_BEFORE_START = 5.00   # Seconds before controller start
TOTAL_RUN_TIME = 200.00         # Total simulation runtime (seconds)
TOTAL_FRAME_BUFFER = 300        # Frame buffer size
NUM_PEDESTRIANS = 0             # Number of pedestrians to spawn
NUM_VEHICLES = 0                # Number of vehicles to spawn
```

### Core Functions

#### `make_carla_settings(args)`

Creates a CarlaSettings object with the required simulation parameters.

**Parameters:**
- `args`: Argument object containing quality_level setting

**Returns:**
- `CarlaSettings`: Configured CARLA settings object

**Configuration:**
- Synchronous mode enabled
- Vehicle and pedestrian counts from constants
- Weather and quality settings applied

**Example:**
```python
import argparse
args = argparse.Namespace(quality_level='Low')
settings = make_carla_settings(args)
```

#### `get_current_pose(measurement)`

Extracts current vehicle pose from CARLA measurements.

**Parameters:**
- `measurement`: CARLA measurement object

**Returns:**
- `tuple`: (x, y, yaw) pose information
  - `x` (float): X position in meters
  - `y` (float): Y position in meters
  - `yaw` (float): Yaw angle in radians

**Example:**
```python
x, y, yaw = get_current_pose(measurement)
print(f"Vehicle at: ({x:.2f}, {y:.2f}), heading: {yaw:.3f} rad")
```

#### `get_start_pos(scene)`

Obtains player start position from the CARLA scene.

**Parameters:**
- `scene`: CARLA scene object

**Returns:**
- `tuple`: (x, y, yaw) starting position
  - `x` (float): Start X position in meters
  - `y` (float): Start Y position in meters
  - `yaw` (float): Start yaw angle in radians

**Example:**
```python
start_x, start_y, start_yaw = get_start_pos(scene)
print(f"Starting position: ({start_x}, {start_y}), yaw: {start_yaw}")
```

#### `send_control_command(client, throttle, steer, brake, hand_brake=False, reverse=False)`

Sends control commands to the CARLA client.

**Parameters:**
- `client`: CARLA client object
- `throttle` (float): Throttle command [0, 1]
- `steer` (float): Steering command [-1, 1]
- `brake` (float): Brake command [0, 1]
- `hand_brake` (bool, optional): Hand brake engagement (default: False)
- `reverse` (bool, optional): Reverse gear (default: False)

**Behavior:**
- Clamps all control values to valid ranges
- Creates VehicleControl object
- Sends control command to client

**Example:**
```python
send_control_command(client, throttle=0.8, steer=0.1, brake=0.0)
```

#### `create_controller_output_dir(output_folder)`

Creates output directory for controller results.

**Parameters:**
- `output_folder` (str): Path to output directory

**Example:**
```python
create_controller_output_dir("./controller_results")
```

#### `store_trajectory_plot(graph, fname)`

Stores trajectory plot to file.

**Parameters:**
- `graph`: Matplotlib graph object
- `fname` (str): Output filename

**Example:**
```python
store_trajectory_plot(plt.gcf(), "trajectory_plot.png")
```

#### `write_trajectory_file(x_list, y_list, v_list, t_list)`

Writes trajectory data to CSV file.

**Parameters:**
- `x_list` (list): List of X positions
- `y_list` (list): List of Y positions  
- `v_list` (list): List of velocities
- `t_list` (list): List of timestamps

**Output:**
- Creates "trajectory.txt" with format: x, y, v, t

**Example:**
```python
x_data = [0, 1, 2, 3]
y_data = [0, 0.5, 1, 1.5]
v_data = [5, 6, 7, 8]
t_data = [0, 0.1, 0.2, 0.3]
write_trajectory_file(x_data, y_data, v_data, t_data)
```

### Timer Class

The `Timer` class provides timing utilities for simulation management.

#### `Timer(period)`

**Constructor Parameters:**
- `period` (float): Period duration for lap timing in seconds

#### Methods

##### `tick(self)`
Increments the step counter.

##### `has_exceeded_lap_period(self)`
**Returns:** `bool` - True if elapsed time exceeds the set period

##### `lap(self)`
Resets the lap timer to current time.

##### `ticks_per_second(self)`
**Returns:** `float` - Current tick rate (FPS)

##### `elapsed_seconds_since_lap(self)`
**Returns:** `float` - Seconds elapsed since last lap

**Example:**
```python
timer = Timer(period=1.0)  # 1 second period
while simulation_running:
    timer.tick()
    if timer.has_exceeded_lap_period():
        fps = timer.ticks_per_second()
        print(f"FPS: {fps:.2f}")
        timer.lap()
```

## CUtils Class

Utility class for managing persistent variables in the controller.

### Class Definition

```python
class CUtils(object):
    def __init__(self)
```

### Methods

#### `create_var(self, var_name, value)`

Creates a persistent variable with the given name and default value.

**Parameters:**
- `var_name` (str): Name of the variable to create
- `value`: Default value for the variable

**Behavior:**
- Only creates the variable if it doesn't already exist
- Allows access via `self.var_name` syntax

**Example:**
```python
utils = CUtils()
utils.create_var('speed_error', 0.0)
utils.create_var('last_timestamp', 0.0)

# Later access:
utils.speed_error = 5.2
current_error = utils.speed_error
```

## Grading and Evaluation

The `grade_c1m7.py` module provides performance evaluation capabilities.

### Core Functions

#### `l2_squared(v, w)`

Computes squared L2 distance between two 1D vectors.

**Parameters:**
- `v` (numpy.array): First vector
- `w` (numpy.array): Second vector

**Returns:**
- `numpy.array`: NxM matrix where D(n,m) = (v_n - w_m)²

**Example:**
```python
import numpy as np
v = np.array([1, 2, 3])
w = np.array([2, 4])
distances = l2_squared(v, w)
print(distances)  # [[1, 9], [0, 4], [1, 1]]
```

#### `grade(waypoints, solution, visualize=False)`

Evaluates controller performance against waypoint trajectory.

**Parameters:**
- `waypoints` (numpy.array): Nx3 matrix with [x, y, v] waypoints
- `solution` (numpy.array): Mx4 matrix with [x, y, v, t] solution trajectory
- `visualize` (bool, optional): Whether to generate visualization plots

**Returns:**
- `dict`: Performance evaluation results containing:
  - `nearest_distance`: Distance to closest waypoints
  - `closest_indices`: Indices of closest solution points
  - `speeds`: Speeds at closest points
  - `pass_fail`: Boolean indicating if solution passes criteria

**Evaluation Criteria:**
- Path accuracy: Solution must stay close to waypoints
- Speed accuracy: Speeds must match waypoint target speeds
- Success thresholds defined by distance and speed tolerances

**Example:**
```python
import numpy as np

# Define waypoints: [x, y, target_speed]
waypoints = np.array([
    [0, 0, 5],
    [10, 0, 8], 
    [20, 5, 6]
])

# Solution trajectory: [x, y, actual_speed, time]
solution = np.array([
    [0.1, 0.05, 5.2, 0],
    [9.8, 0.1, 7.9, 1],
    [19.9, 4.95, 6.1, 2]
])

results = grade(waypoints, solution, visualize=True)
print(f"Test passed: {results['pass_fail']}")
```

## Usage Examples

### Complete Controller Setup and Execution

```python
import numpy as np
from controller2d import Controller2D

# 1. Define waypoints (x, y, desired_speed)
waypoints = [
    [0, 0, 5],      # Start at origin, 5 m/s
    [10, 0, 8],     # Straight line, increase to 8 m/s
    [20, 5, 6],     # Turn, reduce to 6 m/s
    [25, 10, 4]     # Final point, slow to 4 m/s
]

# 2. Initialize controller
controller = Controller2D(waypoints)

# 3. Simulation loop
for frame in range(1000):
    # Get current vehicle state (from CARLA or other source)
    current_x = get_vehicle_x()
    current_y = get_vehicle_y() 
    current_yaw = get_vehicle_yaw()
    current_speed = get_vehicle_speed()
    timestamp = get_timestamp()
    
    # Update controller with current state
    controller.update_values(
        x=current_x,
        y=current_y, 
        yaw=current_yaw,
        speed=current_speed,
        timestamp=timestamp,
        frame=frame
    )
    
    # Compute control commands
    controller.update_controls()
    
    # Get commands and send to vehicle
    throttle, steer, brake = controller.get_commands()
    send_control_to_vehicle(throttle, steer, brake)
```

### CARLA Integration Example

```python
import module_7
from controller2d import Controller2D

def run_carla_simulation():
    # Setup CARLA connection
    args = parse_arguments()
    settings = module_7.make_carla_settings(args)
    
    # Load waypoints
    waypoints = load_waypoints_from_file("racetrack_waypoints.txt")
    
    # Initialize controller
    controller = Controller2D(waypoints)
    
    # Connect to CARLA
    with make_carla_client('localhost', 2000) as client:
        client.load_settings(settings)
        client.start_episode(0)
        
        # Get initial position
        scene = client.load_settings(settings)
        start_x, start_y, start_yaw = module_7.get_start_pos(scene)
        
        # Main simulation loop
        while True:
            measurements, sensor_data = client.read_data()
            
            # Extract current pose
            x, y, yaw = module_7.get_current_pose(measurements)
            speed = measurements.player_measurements.forward_speed
            timestamp = measurements.game_timestamp / 1000.0
            
            # Update controller
            controller.update_values(x, y, yaw, speed, timestamp, frame)
            controller.update_controls()
            
            # Send commands
            throttle, steer, brake = controller.get_commands()
            module_7.send_control_command(client, throttle, steer, brake)
```

### Performance Evaluation Example

```python
import numpy as np
from grade_c1m7 import grade

def evaluate_controller_performance():
    # Load reference waypoints
    waypoints = np.loadtxt("reference_path.csv", delimiter=",")
    
    # Load actual trajectory from controller
    solution = np.loadtxt("controller_trajectory.csv", delimiter=",")
    
    # Evaluate performance
    results = grade(waypoints, solution, visualize=True)
    
    # Print results
    print(f"Performance Evaluation Results:")
    print(f"Test Passed: {results['pass_fail']}")
    print(f"Average Distance Error: {np.mean(results['nearest_distance']):.3f} m")
    print(f"Max Distance Error: {np.max(results['nearest_distance']):.3f} m")
    print(f"Speed Accuracy: {np.mean(np.abs(results['speeds'] - waypoints[:, 2])):.3f} m/s")
    
    return results
```

### Custom Waypoint Generation

```python
import numpy as np
import matplotlib.pyplot as plt

def generate_circular_path(center, radius, num_points, speed):
    """Generate circular waypoint path"""
    angles = np.linspace(0, 2*np.pi, num_points)
    x_points = center[0] + radius * np.cos(angles)
    y_points = center[1] + radius * np.sin(angles)
    
    waypoints = []
    for i in range(num_points):
        waypoints.append([x_points[i], y_points[i], speed])
    
    return waypoints

def generate_figure_eight(width, height, num_points, speed):
    """Generate figure-eight waypoint path"""
    t = np.linspace(0, 2*np.pi, num_points)
    x_points = width * np.sin(t)
    y_points = height * np.sin(t) * np.cos(t)
    
    waypoints = []
    for i in range(num_points):
        waypoints.append([x_points[i], y_points[i], speed])
    
    return waypoints

# Example usage
circular_waypoints = generate_circular_path(center=[0, 0], radius=50, num_points=100, speed=10)
figure_eight_waypoints = generate_figure_eight(width=30, height=20, num_points=200, speed=8)

# Visualize paths
plt.figure(figsize=(12, 5))

plt.subplot(1, 2, 1)
circular_path = np.array(circular_waypoints)
plt.plot(circular_path[:, 0], circular_path[:, 1], 'b-', linewidth=2)
plt.title('Circular Path')
plt.axis('equal')

plt.subplot(1, 2, 2)
eight_path = np.array(figure_eight_waypoints)
plt.plot(eight_path[:, 0], eight_path[:, 1], 'r-', linewidth=2)
plt.title('Figure Eight Path')
plt.axis('equal')

plt.tight_layout()
plt.show()
```

## Configuration

### Controller Parameters

The controller uses several tunable parameters that can be modified for different performance characteristics:

#### Longitudinal Controller (PID) Parameters
```python
# In Controller2D.update_controls()
kp = 1.0    # Proportional gain
ki = 0.3    # Integral gain  
kd = 0.01   # Derivative gain
```

#### Lateral Controller (Stanley) Parameters
```python
# In Controller2D.update_controls()
K_e = 0.3   # Cross-track error gain
```

#### Physical Constraints
```python
# Steering limits (radians)
max_steer = 1.22
min_steer = -1.22

# Control value ranges
throttle_range = [0, 1]
brake_range = [0, 1]
steer_range = [-1, 1]
```

### Simulation Parameters

Configuration options in `module_7.py`:

```python
# Timing
ITER_FOR_SIM_TIMESTEP = 10      # Timestep calculation iterations
WAIT_TIME_BEFORE_START = 5.00   # Startup delay (seconds)
TOTAL_RUN_TIME = 200.00         # Total simulation time (seconds)

# Environment
NUM_PEDESTRIANS = 0             # Pedestrian count
NUM_VEHICLES = 0                # Other vehicle count
SEED_PEDESTRIANS = 0            # Pedestrian randomization seed
SEED_VEHICLES = 0               # Vehicle randomization seed

# Output
CONTROLLER_OUTPUT_FOLDER = "controller_output/"
```

### Performance Tuning Guidelines

1. **Longitudinal Control Tuning:**
   - Increase `kp` for faster speed response (may cause oscillation)
   - Increase `ki` to reduce steady-state speed error
   - Increase `kd` to reduce speed overshoot

2. **Lateral Control Tuning:**
   - Increase `K_e` for tighter path following (may cause instability)
   - Decrease `K_e` for smoother, more stable steering

3. **Path Planning:**
   - Ensure waypoint spacing is appropriate for vehicle speed
   - Smooth speed transitions between waypoints
   - Consider vehicle dynamics when setting target speeds

This documentation provides comprehensive coverage of all public APIs, functions, and components in the PID controller project. Each component includes detailed parameter descriptions, usage examples, and practical implementation guidance.