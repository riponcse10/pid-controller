# Tutorials and Practical Examples

This document provides step-by-step tutorials and practical examples for using the PID controller system effectively.

## Table of Contents

1. [Getting Started](#getting-started)
2. [Basic Controller Tutorial](#basic-controller-tutorial)
3. [CARLA Simulation Integration](#carla-simulation-integration)
4. [Performance Tuning Guide](#performance-tuning-guide)
5. [Custom Waypoint Generation](#custom-waypoint-generation)
6. [Debugging and Troubleshooting](#debugging-and-troubleshooting)
7. [Advanced Usage Examples](#advanced-usage-examples)

## Getting Started

### Prerequisites

```bash
# Required packages
pip install numpy matplotlib

# For CARLA integration
# Install CARLA simulator separately
```

### Project Structure
```
pid-controller/
├── controller2d.py          # Main PID controller
├── module_7.py             # CARLA integration utilities
├── cutils.py               # Utility classes
├── grade_c1m7.py           # Performance evaluation
├── racetrack_waypoints.txt # Sample waypoint data
├── options.cfg             # Configuration file
└── controller_output/      # Output directory
```

## Basic Controller Tutorial

### Step 1: Create Your First Controller

```python
#!/usr/bin/env python3

import numpy as np
import matplotlib.pyplot as plt
from controller2d import Controller2D

def basic_controller_example():
    """
    Basic example demonstrating controller setup and usage
    """
    
    # Step 1: Define a simple straight-line path
    waypoints = [
        [0, 0, 5],    # Start: x=0, y=0, speed=5 m/s
        [20, 0, 8],   # Mid: x=20, y=0, speed=8 m/s  
        [40, 0, 5],   # End: x=40, y=0, speed=5 m/s
    ]
    
    # Step 2: Initialize the controller
    controller = Controller2D(waypoints)
    
    # Step 3: Simulate vehicle movement
    # Starting position and state
    x, y, yaw = 0.0, 0.0, 0.0
    speed = 0.0
    dt = 0.1  # 100ms timestep
    
    # Storage for plotting
    trajectory_x = []
    trajectory_y = []
    speeds = []
    throttle_history = []
    steer_history = []
    
    # Simulation loop
    for frame in range(200):  # 20 seconds at 100ms timesteps
        timestamp = frame * dt
        
        # Update controller with current state
        controller.update_values(x, y, yaw, speed, timestamp, frame)
        
        # Compute control commands
        controller.update_controls()
        
        # Get control outputs
        throttle, steer, brake = controller.get_commands()
        
        # Simple vehicle dynamics (for demonstration)
        # In real application, this would come from simulator/vehicle
        acceleration = throttle * 5.0 - brake * 8.0  # max 5 m/s² accel, 8 m/s² brake
        speed += acceleration * dt
        speed = max(0, speed)  # Don't go backwards
        
        # Update position (simplified kinematics)
        yaw += steer * speed * dt / 2.5  # simplified bicycle model
        x += speed * np.cos(yaw) * dt
        y += speed * np.sin(yaw) * dt
        
        # Store for plotting
        trajectory_x.append(x)
        trajectory_y.append(y)
        speeds.append(speed)
        throttle_history.append(throttle)
        steer_history.append(steer)
        
        # Print status every 50 frames
        if frame % 50 == 0:
            print(f"Time: {timestamp:.1f}s, Pos: ({x:.1f}, {y:.1f}), "
                  f"Speed: {speed:.1f} m/s, Throttle: {throttle:.2f}")
    
    # Plot results
    plot_simulation_results(waypoints, trajectory_x, trajectory_y, 
                          speeds, throttle_history, steer_history)

def plot_simulation_results(waypoints, traj_x, traj_y, speeds, throttle, steer):
    """Plot simulation results"""
    
    fig, ((ax1, ax2), (ax3, ax4)) = plt.subplots(2, 2, figsize=(15, 10))
    
    # Plot 1: Trajectory
    waypoint_array = np.array(waypoints)
    ax1.plot(waypoint_array[:, 0], waypoint_array[:, 1], 'ro-', 
             linewidth=3, markersize=8, label='Waypoints')
    ax1.plot(traj_x, traj_y, 'b-', linewidth=2, label='Actual Trajectory')
    ax1.set_xlabel('X Position (m)')
    ax1.set_ylabel('Y Position (m)')
    ax1.set_title('Vehicle Trajectory')
    ax1.legend()
    ax1.grid(True)
    ax1.axis('equal')
    
    # Plot 2: Speed Profile
    time = np.arange(len(speeds)) * 0.1
    ax2.plot(time, speeds, 'b-', linewidth=2, label='Actual Speed')
    # Add waypoint target speeds
    for i, wp in enumerate(waypoints):
        ax2.axhline(y=wp[2], color='r', linestyle='--', alpha=0.7)
        ax2.text(0, wp[2] + 0.3, f'Target: {wp[2]} m/s', fontsize=10)
    ax2.set_xlabel('Time (s)')
    ax2.set_ylabel('Speed (m/s)')
    ax2.set_title('Speed Profile')
    ax2.legend()
    ax2.grid(True)
    
    # Plot 3: Throttle Command
    ax3.plot(time, throttle, 'g-', linewidth=2)
    ax3.set_xlabel('Time (s)')
    ax3.set_ylabel('Throttle Command')
    ax3.set_title('Throttle Control')
    ax3.set_ylim(0, 1)
    ax3.grid(True)
    
    # Plot 4: Steering Command
    ax4.plot(time, steer, 'r-', linewidth=2)
    ax4.set_xlabel('Time (s)')
    ax4.set_ylabel('Steering Command')
    ax4.set_title('Steering Control')
    ax4.grid(True)
    
    plt.tight_layout()
    plt.savefig('basic_controller_results.png', dpi=300, bbox_inches='tight')
    plt.show()

if __name__ == "__main__":
    basic_controller_example()
```

### Step 2: Understanding Controller Behavior

Run the basic example and observe:

1. **Speed Control**: How the controller accelerates and maintains target speeds
2. **Path Following**: How steering commands keep the vehicle on track
3. **Control Smoothness**: PID parameters affect response smoothness

## CARLA Simulation Integration

### Step 1: Setup CARLA Environment

```python
#!/usr/bin/env python3

import sys
import os
import module_7
from controller2d import Controller2D
import numpy as np

def setup_carla_simulation():
    """
    Complete CARLA simulation setup with controller
    """
    
    # Parse command line arguments (in real usage)
    class Args:
        def __init__(self):
            self.quality_level = 'Low'
            self.host = 'localhost'
            self.port = 2000
    
    args = Args()
    
    # Create CARLA settings
    settings = module_7.make_carla_settings(args)
    
    # Load waypoints from file
    waypoints = load_racetrack_waypoints()
    
    # Initialize controller
    controller = Controller2D(waypoints)
    
    print("CARLA simulation setup complete!")
    print(f"Loaded {len(waypoints)} waypoints")
    
    return settings, controller, waypoints

def load_racetrack_waypoints():
    """
    Load waypoints from the racetrack file
    """
    waypoints = []
    
    try:
        with open('racetrack_waypoints.txt', 'r') as f:
            for line in f:
                if line.strip() and not line.startswith('#'):
                    parts = line.strip().split()
                    if len(parts) >= 3:
                        x = float(parts[0])
                        y = float(parts[1])
                        v = float(parts[2]) if len(parts) > 2 else 10.0
                        waypoints.append([x, y, v])
        
        print(f"Loaded {len(waypoints)} waypoints from file")
        
    except FileNotFoundError:
        print("Waypoints file not found, using default path")
        # Default circular path
        waypoints = generate_circular_waypoints(center=[0, 0], radius=50, 
                                              num_points=50, speed=15)
    
    return waypoints

def generate_circular_waypoints(center, radius, num_points, speed):
    """Generate circular waypoint path"""
    waypoints = []
    angles = np.linspace(0, 2*np.pi, num_points)
    
    for angle in angles:
        x = center[0] + radius * np.cos(angle)
        y = center[1] + radius * np.sin(angle)
        waypoints.append([x, y, speed])
    
    return waypoints

# Main CARLA integration (pseudo-code for reference)
def run_carla_simulation():
    """
    Main CARLA simulation loop
    Note: This requires CARLA to be installed and running
    """
    
    try:
        # This would be the actual CARLA integration
        from carla.client import make_carla_client
        
        settings, controller, waypoints = setup_carla_simulation()
        
        with make_carla_client('localhost', 2000) as client:
            # Load settings and start episode
            client.load_settings(settings)
            client.start_episode(0)
            
            # Get scene for start position
            scene = client.load_settings(settings)
            start_x, start_y, start_yaw = module_7.get_start_pos(scene)
            
            print(f"Starting at: ({start_x:.2f}, {start_y:.2f}), yaw: {start_yaw:.3f}")
            
            frame = 0
            
            # Main simulation loop
            while frame < 2000:  # Run for ~200 seconds
                # Read sensor data and measurements
                measurements, sensor_data = client.read_data()
                
                # Extract current vehicle state
                x, y, yaw = module_7.get_current_pose(measurements)
                speed = measurements.player_measurements.forward_speed
                timestamp = measurements.game_timestamp / 1000.0
                
                # Update controller
                controller.update_values(x, y, yaw, speed, timestamp, frame)
                controller.update_controls()
                
                # Get and send control commands
                throttle, steer, brake = controller.get_commands()
                module_7.send_control_command(client, throttle, steer, brake)
                
                # Log progress
                if frame % 100 == 0:
                    print(f"Frame {frame}: Pos=({x:.1f},{y:.1f}), "
                          f"Speed={speed:.1f}, Throttle={throttle:.2f}")
                
                frame += 1
                
    except ImportError:
        print("CARLA not installed. Use standalone simulation instead.")
        standalone_simulation_example()

def standalone_simulation_example():
    """
    Standalone simulation without CARLA for testing
    """
    print("Running standalone simulation...")
    
    # Load waypoints
    waypoints = load_racetrack_waypoints()
    
    # Run simulation with simple dynamics
    controller = Controller2D(waypoints)
    
    # Simulation parameters
    dt = 0.1
    total_time = 100.0
    steps = int(total_time / dt)
    
    # Initial state
    x, y, yaw = waypoints[0][0], waypoints[0][1], 0.0
    speed = 0.0
    
    # Storage
    trajectory = []
    
    for frame in range(steps):
        timestamp = frame * dt
        
        # Update controller
        controller.update_values(x, y, yaw, speed, timestamp, frame)
        controller.update_controls()
        
        # Get commands
        throttle, steer, brake = controller.get_commands()
        
        # Simple vehicle dynamics
        acceleration = throttle * 4.0 - brake * 6.0
        speed = max(0, speed + acceleration * dt)
        
        # Kinematic bicycle model
        wheelbase = 2.5
        yaw += (speed / wheelbase) * np.tan(steer * 1.22) * dt
        x += speed * np.cos(yaw) * dt
        y += speed * np.sin(yaw) * dt
        
        # Store trajectory
        trajectory.append([x, y, speed, timestamp])
        
        if frame % 100 == 0:
            print(f"Time: {timestamp:.1f}s, Position: ({x:.1f}, {y:.1f}), Speed: {speed:.1f}")
    
    # Save results
    save_trajectory_results(trajectory, waypoints)

def save_trajectory_results(trajectory, waypoints):
    """Save simulation results"""
    
    # Save trajectory data
    module_7.write_trajectory_file(
        x_list=[t[0] for t in trajectory],
        y_list=[t[1] for t in trajectory], 
        v_list=[t[2] for t in trajectory],
        t_list=[t[3] for t in trajectory]
    )
    
    print("Trajectory saved to trajectory.txt")
    
    # Evaluate performance
    from grade_c1m7 import grade
    
    waypoint_array = np.array(waypoints)
    solution_array = np.array(trajectory)
    
    results = grade(waypoint_array, solution_array, visualize=True)
    
    print(f"\nPerformance Results:")
    print(f"Test Passed: {results['pass_fail']}")
    if 'nearest_distance' in results:
        print(f"Average Distance Error: {np.mean(results['nearest_distance']):.3f} m")
        print(f"Max Distance Error: {np.max(results['nearest_distance']):.3f} m")

if __name__ == "__main__":
    run_carla_simulation()
```

## Performance Tuning Guide

### Understanding PID Parameters

```python
def pid_tuning_example():
    """
    Demonstrate the effect of different PID parameters
    """
    
    # Test waypoints with speed changes
    waypoints = [
        [0, 0, 5],
        [20, 0, 10],   # Speed up
        [40, 0, 5],    # Slow down
        [60, 0, 8]     # Speed up again
    ]
    
    # Different PID parameter sets to test
    pid_configs = [
        {"name": "Conservative", "kp": 0.5, "ki": 0.1, "kd": 0.01},
        {"name": "Default", "kp": 1.0, "ki": 0.3, "kd": 0.01},
        {"name": "Aggressive", "kp": 2.0, "ki": 0.5, "kd": 0.02},
        {"name": "High Derivative", "kp": 1.0, "ki": 0.3, "kd": 0.1}
    ]
    
    results = {}
    
    for config in pid_configs:
        print(f"\nTesting {config['name']} PID configuration...")
        
        # Run simulation with specific PID parameters
        trajectory = simulate_with_pid_params(waypoints, config)
        results[config['name']] = trajectory
    
    # Plot comparison
    plot_pid_comparison(waypoints, results)

def simulate_with_pid_params(waypoints, pid_config):
    """
    Run simulation with specific PID parameters
    Note: This requires modifying controller2d.py to accept parameters
    or creating a custom version for tuning
    """
    
    # For this example, we'll simulate the expected behavior
    # In practice, you'd modify the Controller2D class
    
    controller = Controller2D(waypoints)
    
    # Override PID parameters (this would require modifying the class)
    # controller.kp = pid_config['kp']
    # controller.ki = pid_config['ki'] 
    # controller.kd = pid_config['kd']
    
    # Run simulation
    trajectory = []
    x, y, yaw, speed = 0, 0, 0, 0
    dt = 0.1
    
    for frame in range(300):
        timestamp = frame * dt
        
        controller.update_values(x, y, yaw, speed, timestamp, frame)
        controller.update_controls()
        
        throttle, steer, brake = controller.get_commands()
        
        # Simple dynamics
        acceleration = throttle * 5.0 - brake * 8.0
        speed = max(0, speed + acceleration * dt)
        
        yaw += steer * speed * dt / 2.5
        x += speed * np.cos(yaw) * dt
        y += speed * np.sin(yaw) * dt
        
        trajectory.append([x, y, speed, timestamp])
    
    return trajectory

def plot_pid_comparison(waypoints, results):
    """Plot comparison of different PID configurations"""
    
    plt.figure(figsize=(15, 10))
    
    # Plot trajectories
    plt.subplot(2, 2, 1)
    waypoint_array = np.array(waypoints)
    plt.plot(waypoint_array[:, 0], waypoint_array[:, 1], 'ko-', 
             markersize=8, linewidth=3, label='Waypoints')
    
    colors = ['blue', 'red', 'green', 'orange']
    for i, (name, trajectory) in enumerate(results.items()):
        traj_array = np.array(trajectory)
        plt.plot(traj_array[:, 0], traj_array[:, 1], 
                color=colors[i], linewidth=2, label=name)
    
    plt.xlabel('X Position (m)')
    plt.ylabel('Y Position (m)')
    plt.title('Trajectory Comparison')
    plt.legend()
    plt.grid(True)
    
    # Plot speed profiles
    plt.subplot(2, 2, 2)
    for i, (name, trajectory) in enumerate(results.items()):
        traj_array = np.array(trajectory)
        plt.plot(traj_array[:, 3], traj_array[:, 2], 
                color=colors[i], linewidth=2, label=name)
    
    # Add target speeds
    for wp in waypoints:
        plt.axhline(y=wp[2], color='black', linestyle='--', alpha=0.5)
    
    plt.xlabel('Time (s)')
    plt.ylabel('Speed (m/s)')
    plt.title('Speed Response Comparison')
    plt.legend()
    plt.grid(True)
    
    plt.tight_layout()
    plt.savefig('pid_tuning_comparison.png', dpi=300, bbox_inches='tight')
    plt.show()
```

### Lateral Controller Tuning

```python
def stanley_controller_tuning():
    """
    Demonstrate lateral controller (Stanley) parameter tuning
    """
    
    # Create a curved path for testing lateral control
    waypoints = []
    for i in range(20):
        x = i * 2
        y = 5 * np.sin(i * 0.3)  # Sinusoidal path
        v = 10  # Constant speed
        waypoints.append([x, y, v])
    
    # Different Stanley controller gains
    K_e_values = [0.1, 0.3, 0.5, 1.0]
    
    print("Testing Stanley controller with different cross-track gains...")
    
    for K_e in K_e_values:
        print(f"\nTesting K_e = {K_e}")
        
        # Simulate with different K_e values
        # This would require modifying the controller code
        trajectory = simulate_with_stanley_gain(waypoints, K_e)
        
        # Analyze cross-track error
        cross_track_errors = calculate_cross_track_errors(waypoints, trajectory)
        
        print(f"Average cross-track error: {np.mean(np.abs(cross_track_errors)):.3f} m")
        print(f"Max cross-track error: {np.max(np.abs(cross_track_errors)):.3f} m")

def calculate_cross_track_errors(waypoints, trajectory):
    """Calculate cross-track errors for trajectory"""
    
    waypoint_array = np.array(waypoints)
    trajectory_array = np.array(trajectory)
    
    errors = []
    
    for point in trajectory_array:
        x, y = point[0], point[1]
        
        # Find closest waypoint
        distances = np.sqrt((waypoint_array[:, 0] - x)**2 + 
                           (waypoint_array[:, 1] - y)**2)
        closest_idx = np.argmin(distances)
        
        # Calculate cross-track error (simplified)
        error = distances[closest_idx]
        errors.append(error)
    
    return errors
```

## Custom Waypoint Generation

### Creating Different Path Types

```python
import numpy as np
import matplotlib.pyplot as plt

def generate_custom_paths():
    """
    Generate various types of waypoint paths for testing
    """
    
    # 1. Straight line with speed variations
    straight_path = generate_straight_line_path(
        start=[0, 0], end=[100, 0], num_points=20, 
        speed_profile='variable'
    )
    
    # 2. Circular track
    circular_path = generate_circular_path(
        center=[0, 0], radius=50, num_points=100, speed=15
    )
    
    # 3. Figure-eight track
    figure_eight = generate_figure_eight_path(
        width=40, height=30, num_points=200, speed=12
    )
    
    # 4. S-curve path
    s_curve = generate_s_curve_path(
        length=80, amplitude=20, num_points=50, speed=10
    )
    
    # 5. Complex track with elevation changes (2D projection)
    complex_track = generate_complex_track()
    
    # Visualize all paths
    plot_all_paths([
        ("Straight Line", straight_path),
        ("Circular", circular_path), 
        ("Figure Eight", figure_eight),
        ("S-Curve", s_curve),
        ("Complex Track", complex_track)
    ])
    
    return {
        'straight': straight_path,
        'circular': circular_path,
        'figure_eight': figure_eight,
        's_curve': s_curve,
        'complex': complex_track
    }

def generate_straight_line_path(start, end, num_points, speed_profile='constant'):
    """Generate straight line path with various speed profiles"""
    
    x_points = np.linspace(start[0], end[0], num_points)
    y_points = np.linspace(start[1], end[1], num_points)
    
    waypoints = []
    
    for i, (x, y) in enumerate(zip(x_points, y_points)):
        if speed_profile == 'constant':
            speed = 10.0
        elif speed_profile == 'variable':
            # Accelerate, cruise, decelerate
            progress = i / (num_points - 1)
            if progress < 0.3:
                speed = 5 + 10 * (progress / 0.3)  # Accelerate to 15
            elif progress < 0.7:
                speed = 15  # Cruise
            else:
                speed = 15 - 10 * ((progress - 0.7) / 0.3)  # Decelerate to 5
        elif speed_profile == 'sinusoidal':
            speed = 10 + 5 * np.sin(i * 0.5)
        
        waypoints.append([x, y, max(5, speed)])  # Minimum 5 m/s
    
    return waypoints

def generate_circular_path(center, radius, num_points, speed):
    """Generate circular waypoint path"""
    angles = np.linspace(0, 2*np.pi, num_points)
    waypoints = []
    
    for angle in angles:
        x = center[0] + radius * np.cos(angle)
        y = center[1] + radius * np.sin(angle)
        
        # Variable speed based on curvature (slower in sharper turns)
        # For circle, curvature is constant, but we can vary for realism
        turn_speed = speed * (0.8 + 0.2 * np.cos(2 * angle))
        
        waypoints.append([x, y, max(5, turn_speed)])
    
    return waypoints

def generate_figure_eight_path(width, height, num_points, speed):
    """Generate figure-eight waypoint path"""
    t = np.linspace(0, 2*np.pi, num_points)
    waypoints = []
    
    for time in t:
        x = width * np.sin(time)
        y = height * np.sin(time) * np.cos(time)
        
        # Vary speed based on curvature
        # Higher curvature (tighter turns) = lower speed
        curvature = abs(np.cos(time))  # Simplified curvature measure
        turn_speed = speed * (0.6 + 0.4 * (1 - curvature))
        
        waypoints.append([x, y, max(5, turn_speed)])
    
    return waypoints

def generate_s_curve_path(length, amplitude, num_points, speed):
    """Generate S-curve waypoint path"""
    x_points = np.linspace(0, length, num_points)
    waypoints = []
    
    for x in x_points:
        # S-curve using tanh function
        y = amplitude * np.tanh((x - length/2) / (length/8))
        
        # Calculate approximate curvature for speed adjustment
        progress = x / length
        curvature_factor = abs(np.cosh((x - length/2) / (length/8))**(-2))
        turn_speed = speed * (0.7 + 0.3 * (1 - curvature_factor))
        
        waypoints.append([x, y, max(5, turn_speed)])
    
    return waypoints

def generate_complex_track():
    """Generate a complex racing track"""
    waypoints = []
    
    # Straight section
    for x in np.linspace(0, 50, 25):
        waypoints.append([x, 0, 20])
    
    # Right turn
    center = [50, -30]
    radius = 30
    angles = np.linspace(np.pi/2, 0, 20)
    for angle in angles:
        x = center[0] + radius * np.cos(angle)
        y = center[1] + radius * np.sin(angle)
        waypoints.append([x, y, 12])
    
    # Another straight
    for x in np.linspace(80, 120, 20):
        waypoints.append([x, -30, 18])
    
    # Left turn
    center = [120, 0]
    radius = 30
    angles = np.linspace(-np.pi/2, -np.pi, 20)
    for angle in angles:
        x = center[0] + radius * np.cos(angle)
        y = center[1] + radius * np.sin(angle)
        waypoints.append([x, y, 10])
    
    # Final straight back to start
    for x in np.linspace(120, 0, 30):
        y = 30 - 30 * (x / 120)  # Diagonal back
        waypoints.append([x, y, 15])
    
    return waypoints

def plot_all_paths(path_list):
    """Plot all generated paths"""
    
    fig, axes = plt.subplots(2, 3, figsize=(18, 12))
    axes = axes.flatten()
    
    for i, (name, waypoints) in enumerate(path_list):
        if i >= len(axes):
            break
            
        waypoint_array = np.array(waypoints)
        
        ax = axes[i]
        
        # Plot path
        ax.plot(waypoint_array[:, 0], waypoint_array[:, 1], 'b-', 
                linewidth=2, label='Path')
        
        # Color code by speed
        scatter = ax.scatter(waypoint_array[:, 0], waypoint_array[:, 1], 
                           c=waypoint_array[:, 2], cmap='RdYlGn', 
                           s=30, alpha=0.7)
        
        ax.set_title(f'{name} Path')
        ax.set_xlabel('X Position (m)')
        ax.set_ylabel('Y Position (m)')
        ax.grid(True)
        ax.axis('equal')
        
        # Add colorbar for speed
        plt.colorbar(scatter, ax=ax, label='Speed (m/s)')
    
    # Remove empty subplot
    if len(path_list) < len(axes):
        fig.delaxes(axes[-1])
    
    plt.tight_layout()
    plt.savefig('custom_waypoint_paths.png', dpi=300, bbox_inches='tight')
    plt.show()

def save_waypoints_to_file(waypoints, filename):
    """Save waypoints to file in the expected format"""
    
    with open(filename, 'w') as f:
        f.write("# Waypoints file\n")
        f.write("# Format: x y speed\n")
        
        for waypoint in waypoints:
            f.write(f"{waypoint[0]:.6f} {waypoint[1]:.6f} {waypoint[2]:.6f}\n")
    
    print(f"Saved {len(waypoints)} waypoints to {filename}")

# Example usage
if __name__ == "__main__":
    paths = generate_custom_paths()
    
    # Save a specific path for use
    save_waypoints_to_file(paths['circular'], 'circular_track.txt')
    save_waypoints_to_file(paths['complex'], 'complex_track.txt')
```

## Debugging and Troubleshooting

### Common Issues and Solutions

```python
def debug_controller_performance():
    """
    Debugging utilities for controller performance issues
    """
    
    print("Controller Debugging Guide")
    print("=" * 50)
    
    # Issue 1: Vehicle oscillates around target speed
    print("\n1. Speed Oscillation Issues:")
    print("   Symptoms: Vehicle speed oscillates around target")
    print("   Causes: High proportional gain (kp) or integral windup")
    print("   Solutions:")
    print("   - Reduce kp (try 0.5 instead of 1.0)")
    print("   - Add integral clamping")
    print("   - Increase derivative gain (kd) for damping")
    
    # Issue 2: Vehicle doesn't follow path accurately
    print("\n2. Path Following Issues:")
    print("   Symptoms: Large cross-track errors")
    print("   Causes: Low Stanley controller gain or poor waypoint spacing")
    print("   Solutions:")
    print("   - Increase K_e (try 0.5 instead of 0.3)")
    print("   - Check waypoint spacing (should be 1-5 meters apart)")
    print("   - Verify waypoint coordinate system")
    
    # Issue 3: Control commands saturate
    print("\n3. Control Saturation:")
    print("   Symptoms: Throttle/steering at limits constantly")
    print("   Causes: Unrealistic target speeds or tight waypoints")
    print("   Solutions:")
    print("   - Reduce target speeds in turns")
    print("   - Increase waypoint spacing")
    print("   - Check vehicle physical limits")

def create_debug_plots(controller, simulation_data):
    """
    Create diagnostic plots for controller debugging
    """
    
    # Extract data
    times = [d['timestamp'] for d in simulation_data]
    speeds = [d['speed'] for d in simulation_data]
    target_speeds = [d['target_speed'] for d in simulation_data]
    throttles = [d['throttle'] for d in simulation_data]
    steers = [d['steer'] for d in simulation_data]
    cross_track_errors = [d['cross_track_error'] for d in simulation_data]
    
    fig, axes = plt.subplots(2, 2, figsize=(15, 10))
    
    # Speed tracking
    axes[0,0].plot(times, speeds, 'b-', label='Actual Speed')
    axes[0,0].plot(times, target_speeds, 'r--', label='Target Speed')
    axes[0,0].set_xlabel('Time (s)')
    axes[0,0].set_ylabel('Speed (m/s)')
    axes[0,0].set_title('Speed Tracking Performance')
    axes[0,0].legend()
    axes[0,0].grid(True)
    
    # Control commands
    axes[0,1].plot(times, throttles, 'g-', label='Throttle')
    axes[0,1].plot(times, steers, 'r-', label='Steering')
    axes[0,1].set_xlabel('Time (s)')
    axes[0,1].set_ylabel('Command Value')
    axes[0,1].set_title('Control Commands')
    axes[0,1].legend()
    axes[0,1].grid(True)
    
    # Cross-track error
    axes[1,0].plot(times, cross_track_errors, 'purple')
    axes[1,0].set_xlabel('Time (s)')
    axes[1,0].set_ylabel('Cross-track Error (m)')
    axes[1,0].set_title('Path Following Error')
    axes[1,0].grid(True)
    
    # Error statistics
    speed_error = np.array(target_speeds) - np.array(speeds)
    axes[1,1].hist(speed_error, bins=30, alpha=0.7)
    axes[1,1].set_xlabel('Speed Error (m/s)')
    axes[1,1].set_ylabel('Frequency')
    axes[1,1].set_title('Speed Error Distribution')
    axes[1,1].grid(True)
    
    plt.tight_layout()
    plt.savefig('controller_debug_plots.png', dpi=300, bbox_inches='tight')
    plt.show()
    
    # Print statistics
    print(f"\nPerformance Statistics:")
    print(f"Average speed error: {np.mean(np.abs(speed_error)):.3f} m/s")
    print(f"Max speed error: {np.max(np.abs(speed_error)):.3f} m/s")
    print(f"Average cross-track error: {np.mean(np.abs(cross_track_errors)):.3f} m")
    print(f"Max cross-track error: {np.max(np.abs(cross_track_errors)):.3f} m")
```

## Advanced Usage Examples

### Multi-Segment Path Planning

```python
def advanced_path_planning():
    """
    Advanced path planning with different segments
    """
    
    # Define path segments with different characteristics
    segments = [
        {
            'type': 'straight',
            'start': [0, 0],
            'end': [50, 0], 
            'speed': 20,
            'points': 25
        },
        {
            'type': 'turn',
            'center': [50, -25],
            'radius': 25,
            'start_angle': np.pi/2,
            'end_angle': 0,
            'speed': 12,
            'points': 20
        },
        {
            'type': 'straight',
            'start': [75, -25],
            'end': [125, -25],
            'speed': 18,
            'points': 25
        }
    ]
    
    # Generate complete waypoint path
    complete_path = []
    
    for segment in segments:
        segment_waypoints = generate_segment_waypoints(segment)
        complete_path.extend(segment_waypoints)
    
    return complete_path

def generate_segment_waypoints(segment):
    """Generate waypoints for a path segment"""
    
    waypoints = []
    
    if segment['type'] == 'straight':
        x_points = np.linspace(segment['start'][0], segment['end'][0], segment['points'])
        y_points = np.linspace(segment['start'][1], segment['end'][1], segment['points'])
        
        for x, y in zip(x_points, y_points):
            waypoints.append([x, y, segment['speed']])
    
    elif segment['type'] == 'turn':
        angles = np.linspace(segment['start_angle'], segment['end_angle'], segment['points'])
        
        for angle in angles:
            x = segment['center'][0] + segment['radius'] * np.cos(angle)
            y = segment['center'][1] + segment['radius'] * np.sin(angle)
            waypoints.append([x, y, segment['speed']])
    
    return waypoints

def adaptive_speed_control():
    """
    Implement adaptive speed control based on path curvature
    """
    
    def calculate_path_curvature(waypoints):
        """Calculate curvature at each waypoint"""
        
        curvatures = []
        waypoint_array = np.array(waypoints)
        
        for i in range(1, len(waypoints) - 1):
            # Use three-point curvature calculation
            p1 = waypoint_array[i-1, :2]
            p2 = waypoint_array[i, :2]
            p3 = waypoint_array[i+1, :2]
            
            # Calculate curvature using cross product method
            a = np.linalg.norm(p2 - p1)
            b = np.linalg.norm(p3 - p2)
            c = np.linalg.norm(p3 - p1)
            
            if a > 0 and b > 0:
                area = 0.5 * abs(np.cross(p2 - p1, p3 - p1))
                curvature = 4 * area / (a * b * c)
            else:
                curvature = 0
            
            curvatures.append(curvature)
        
        # Add boundary values
        curvatures.insert(0, curvatures[0] if curvatures else 0)
        curvatures.append(curvatures[-1] if curvatures else 0)
        
        return curvatures
    
    # Example usage
    base_waypoints = generate_figure_eight_path(40, 30, 100, 15)
    curvatures = calculate_path_curvature(base_waypoints)
    
    # Adjust speeds based on curvature
    adaptive_waypoints = []
    for waypoint, curvature in zip(base_waypoints, curvatures):
        # Reduce speed in high curvature areas
        max_speed = 15
        min_speed = 8
        curvature_factor = min(1.0, curvature * 50)  # Scale curvature
        adapted_speed = max_speed - (max_speed - min_speed) * curvature_factor
        
        adaptive_waypoints.append([waypoint[0], waypoint[1], adapted_speed])
    
    return adaptive_waypoints, curvatures
```

This comprehensive tutorial and examples document provides practical guidance for using the PID controller system effectively. Each section builds upon the previous ones, from basic usage to advanced techniques and debugging strategies.