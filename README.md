## PID Controller for CARLA Waypoint Follower

This repository contains a 2D controller implementation and an assessment client for following waypoints in the CARLA simulator. It includes:
- A longitudinal PID and lateral Stanley controller (`controller2d.Controller2D`)
- A full client script to run the waypoint-following assessment in CARLA (`module_7.py`)
- A grading/visualization script to compare a saved trajectory to ground-truth waypoints (`grade_c1m7.py`)

### Prerequisites
- Python 3.8+
- NumPy, Matplotlib
- CARLA simulator with the Python API available in your environment
- The CARLA example dependency `live_plotter` (usually included with old CARLA 0.8.x examples)

If you only want to run the grader, you just need NumPy and Matplotlib.

Example install for core Python dependencies:
```bash
pip install numpy matplotlib
```

Note: CARLA’s Python API is distributed with CARLA and not typically installed via pip. Ensure `PYTHONPATH` is set to include CARLA’s `PythonClient`/API path if needed.

### Project Structure
- `controller2d.py`: 2D controller class (PID + Stanley) used by the client
- `module_7.py`: CARLA client and demo loop (loads waypoints, runs controller, saves outputs)
- `grade_c1m7.py`: Grading and visualization of solution vs. waypoints
- `cutils.py`: Small helper for persistent variables inside the controller
- `options.cfg`: Demo plotting options
- `racetrack_waypoints.txt`: Waypoints with target speeds

### Quickstart

- Run the CARLA waypoint-following demo (requires a running CARLA server):
```bash
python3 module_7.py --host localhost --port 2000 -q Low
```
This will generate plots and a `controller_output/trajectory.txt` file with the driven path and speeds.

- Grade a saved trajectory against waypoints and visualize:
```bash
python3 grade_c1m7.py racetrack_waypoints.txt controller_output/trajectory.txt
```

### Minimal Example: Using Controller2D directly
```python
import numpy as np
from controller2d import Controller2D

# waypoints: list of [x, y, v_desired]
waypoints = [[0.0, 0.0, 5.0], [10.0, 0.0, 5.0], [20.0, 0.0, 5.0]]
ctrl = Controller2D(waypoints)

# Simulated state update
ctrl.update_values(x=0.0, y=0.2, yaw=0.0, speed=0.0, timestamp=0.1, frame=1)
ctrl.update_controls()
throttle, steer, brake = ctrl.get_commands()
print(throttle, steer, brake)

# Update waypoints at runtime if needed
ctrl.update_waypoints(waypoints)
```

### Configuration
Adjust live plotting behavior in `options.cfg`:
- `live_plotting`: true/false
- `live_plotting_period`: seconds per plot refresh (0 for every iteration)

### API Reference
See the full API reference with function/class documentation and examples in:
- `docs/API.md`

### License
This project uses components licensed under the MIT license.
