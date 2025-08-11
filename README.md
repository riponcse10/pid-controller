# PID Controller for CARLA Waypoint Following

A comprehensive 2D PID controller implementation for autonomous vehicle navigation in the CARLA simulator. This project provides both longitudinal (speed) and lateral (steering) control using PID and Stanley controller algorithms.

## Features

- **Longitudinal Control**: PID-based speed control with configurable gains
- **Lateral Control**: Stanley controller for path following
- **CARLA Integration**: Complete integration with CARLA simulator
- **Performance Evaluation**: Built-in grading and visualization tools
- **Flexible Waypoint Management**: Support for various path types and formats
- **Comprehensive Documentation**: Detailed API documentation and tutorials

## Quick Start

### Basic Usage

```python
from controller2d import Controller2D

# Define waypoints [x, y, target_speed]
waypoints = [[0, 0, 5], [20, 0, 8], [40, 5, 6]]

# Initialize controller
controller = Controller2D(waypoints)

# In your simulation loop:
controller.update_values(x, y, yaw, speed, timestamp, frame)
controller.update_controls()
throttle, steer, brake = controller.get_commands()
```

### CARLA Integration

```python
import module_7
from controller2d import Controller2D

# Setup CARLA environment
settings = module_7.make_carla_settings(args)
controller = Controller2D(waypoints)

# In simulation loop:
x, y, yaw = module_7.get_current_pose(measurements)
controller.update_values(x, y, yaw, speed, timestamp, frame)
controller.update_controls()
throttle, steer, brake = controller.get_commands()
module_7.send_control_command(client, throttle, steer, brake)
```

## Documentation

### 📚 Complete Documentation Set

- **[API Documentation](API_DOCUMENTATION.md)** - Comprehensive API reference with detailed explanations
- **[Function Reference](FUNCTION_REFERENCE.md)** - Quick lookup guide for all functions and methods  
- **[Tutorials and Examples](TUTORIALS_AND_EXAMPLES.md)** - Step-by-step guides and practical examples

### 🎯 Key Components

| Component | Description | Documentation |
|-----------|-------------|---------------|
| **Controller2D** | Main PID controller class | [API Docs](API_DOCUMENTATION.md#controller2d-class) |
| **Module 7** | CARLA integration utilities | [API Docs](API_DOCUMENTATION.md#module-7-utilities) |
| **CUtils** | Persistent variable management | [API Docs](API_DOCUMENTATION.md#cutils-class) |
| **Grading System** | Performance evaluation tools | [API Docs](API_DOCUMENTATION.md#grading-and-evaluation) |

## Installation

### Prerequisites

```bash
# Required packages
pip install numpy matplotlib

# For CARLA integration (optional)
# Install CARLA simulator separately
```

### Project Structure

```
pid-controller/
├── controller2d.py              # Main PID controller
├── module_7.py                 # CARLA integration utilities  
├── cutils.py                   # Utility classes
├── grade_c1m7.py               # Performance evaluation
├── racetrack_waypoints.txt     # Sample waypoint data
├── options.cfg                 # Configuration file
├── API_DOCUMENTATION.md        # Complete API reference
├── FUNCTION_REFERENCE.md       # Quick function lookup
├── TUTORIALS_AND_EXAMPLES.md   # Tutorials and examples
└── controller_output/          # Output directory
```

## Usage Examples

### 1. Basic Controller Setup

```python
import numpy as np
from controller2d import Controller2D

# Create waypoints
waypoints = [
    [0, 0, 5],      # Start at origin, 5 m/s
    [20, 0, 10],    # Accelerate to 10 m/s
    [40, 5, 8],     # Turn and reduce speed
    [60, 10, 6]     # Final waypoint
]

# Initialize and run controller
controller = Controller2D(waypoints)

# Simulation loop (simplified)
for frame in range(1000):
    # Update vehicle state
    controller.update_values(x, y, yaw, speed, timestamp, frame)
    
    # Compute control commands
    controller.update_controls()
    
    # Get outputs
    throttle, steer, brake = controller.get_commands()
    
    # Apply to vehicle (implementation specific)
    apply_control_commands(throttle, steer, brake)
```

### 2. Custom Waypoint Generation

```python
def generate_circular_path(center, radius, num_points, speed):
    """Generate circular waypoint path"""
    angles = np.linspace(0, 2*np.pi, num_points)
    waypoints = []
    
    for angle in angles:
        x = center[0] + radius * np.cos(angle)
        y = center[1] + radius * np.sin(angle)
        waypoints.append([x, y, speed])
    
    return waypoints

# Create circular track
circular_waypoints = generate_circular_path([0, 0], 50, 100, 15)
controller = Controller2D(circular_waypoints)
```

### 3. Performance Evaluation

```python
from grade_c1m7 import grade
import numpy as np

# Load reference waypoints and actual trajectory
waypoints = np.array([[0, 0, 5], [10, 0, 8], [20, 5, 6]])
trajectory = np.array([[0.1, 0, 5.2, 0], [9.9, 0.1, 7.8, 1], [19.8, 4.9, 6.1, 2]])

# Evaluate performance
results = grade(waypoints, trajectory, visualize=True)
print(f"Test passed: {results['pass_fail']}")
```

## Configuration

### Controller Parameters

The controller uses tunable parameters that can be modified for different performance characteristics:

```python
# PID Parameters (in Controller2D.update_controls())
kp = 1.0    # Proportional gain
ki = 0.3    # Integral gain  
kd = 0.01   # Derivative gain

# Stanley Controller Parameters
K_e = 0.3   # Cross-track error gain
```

### Physical Constraints

```python
# Control limits
throttle_range = [0, 1]      # 0-100%
brake_range = [0, 1]         # 0-100%  
steer_range = [-1, 1]        # Normalized
steer_rad_range = [-1.22, 1.22]  # ±70 degrees in radians
```

## Performance Tuning

### Longitudinal Control (Speed)

- **Increase kp**: Faster speed response (may cause oscillation)
- **Increase ki**: Reduce steady-state speed error
- **Increase kd**: Reduce speed overshoot and oscillations

### Lateral Control (Steering)

- **Increase K_e**: Tighter path following (may cause instability)
- **Decrease K_e**: Smoother, more stable steering

## Troubleshooting

### Common Issues

1. **Speed Oscillation**
   - Reduce proportional gain (kp)
   - Increase derivative gain (kd)

2. **Poor Path Following**
   - Increase Stanley gain (K_e)
   - Check waypoint spacing (1-5m recommended)

3. **Control Saturation**
   - Reduce target speeds in curves
   - Increase waypoint spacing

See [Tutorials and Examples](TUTORIALS_AND_EXAMPLES.md#debugging-and-troubleshooting) for detailed debugging guide.

## Contributing

This project provides a complete PID controller implementation with comprehensive documentation. Feel free to extend and modify for your specific use cases.

## License

This project is provided as educational material for autonomous vehicle control systems.

---

**📖 For detailed information, see the complete documentation:**
- [API Documentation](API_DOCUMENTATION.md) - Complete API reference
- [Function Reference](FUNCTION_REFERENCE.md) - Quick lookup guide  
- [Tutorials and Examples](TUTORIALS_AND_EXAMPLES.md) - Step-by-step tutorials
