# API Documentation

Complete API reference for the UAV Strategic Deconfliction System.

## Table of Contents

1. [Core Models](#core-models)
2. [Deconfliction Service](#deconfliction-service)
3. [Trajectory Operations](#trajectory-operations)
4. [Conflict Detection](#conflict-detection)
5. [Visualization](#visualization)
6. [Reporting](#reporting)
7. [Utilities](#utilities)

---

## Core Models

### `Waypoint`

Represents a single point in 3D space with optional timestamp.

```python
from src.core.models import Waypoint

# Create a waypoint
wp = Waypoint(x=100.0, y=50.0, z=75.0, timestamp=30.0)

# Access properties
print(wp.x, wp.y, wp.z)  # Coordinates
print(wp.timestamp)       # Time at this point (optional)
```

**Parameters:**
| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `x` | float | required | X coordinate (meters) |
| `y` | float | required | Y coordinate (meters) |
| `z` | float | 0.0 | Altitude (meters) |
| `timestamp` | float | None | Time at waypoint (seconds) |

---

### `Mission`

Represents a planned drone mission with waypoints and time bounds.

```python
from src.core.models import Mission, Waypoint

# Method 1: Direct construction
mission = Mission(
    drone_id="drone_001",
    waypoints=[Waypoint(0, 0, 50), Waypoint(100, 100, 50)],
    start_time=0.0,
    end_time=60.0
)

# Method 2: From waypoint list
mission = Mission.from_waypoint_list(
    drone_id="drone_001",
    waypoints=[
        Waypoint(0, 0, 50),
        Waypoint(100, 100, 50),
    ],
    start_time=0.0,
    end_time=60.0
)
```

**Parameters:**
| Parameter | Type | Description |
|-----------|------|-------------|
| `drone_id` | str | Unique identifier for the drone |
| `waypoints` | List[Waypoint] | Ordered list of waypoints |
| `start_time` | float | Mission start time (seconds) |
| `end_time` | float | Mission end time (seconds) |

---

### `Flight`

Represents an existing flight in the airspace (uses waypoint timestamps).

```python
from src.core.models import Flight, Waypoint

flight = Flight.from_waypoint_list(
    drone_id="other_drone",
    waypoints=[
        Waypoint(50, 0, 50, timestamp=10.0),
        Waypoint(50, 100, 50, timestamp=40.0),
    ]
)
```

---

### `DeconflictionResult`

Result of a conflict check operation.

```python
result = service.check_mission(mission, others)

# Properties
result.status          # DeconflictionStatus.CLEAR or .CONFLICT
result.is_clear        # bool - True if no conflicts
result.has_conflicts   # bool - True if conflicts found
result.conflicts       # List[ConflictInfo] - Conflict details
result.conflict_count  # int - Number of conflicts
result.checked_flights # int - Number of flights checked
result.safety_buffer   # float - Safety buffer used
result.performance     # PerformanceMetrics - Timing info

# Convert to dict/JSON
result_dict = result.to_dict()
```

---

### `ConflictInfo`

Details about a detected conflict.

```python
for conflict in result.conflicts:
    print(conflict.conflicting_drone_id)    # ID of conflicting drone
    print(conflict.conflict_time_start)      # Start of conflict window
    print(conflict.conflict_time_end)        # End of conflict window
    print(conflict.conflict_location)        # (x, y, z) tuple
    print(conflict.min_separation_distance)  # Minimum distance during conflict
```

---

## Deconfliction Service

### `DeconflictionService`

Main API for conflict detection.

```python
from src.services.deconfliction_service import DeconflictionService

# Create service
service = DeconflictionService(
    safety_buffer=10.0,      # Minimum separation (meters)
    time_resolution=0.1      # Sampling interval (seconds)
)

# Check mission
result = service.check_mission(primary_mission, other_flights)

# Get human-readable summary
summary = service.get_status_summary(result)
print(summary)
```

**Methods:**

#### `check_mission(primary, others) -> DeconflictionResult`
Check a mission against other flights.

#### `check_mission_json(primary_dict, others_dicts) -> dict`
Check using dictionary inputs, returns dictionary.

#### `get_status_summary(result) -> str`
Get human-readable summary of result.

---

## Trajectory Operations

### `Trajectory`

Interpolated trajectory representation.

```python
from src.core.trajectory import Trajectory

# Create from Mission
trajectory = Trajectory.from_mission(mission)

# Create from Flight
trajectory = Trajectory.from_flight(flight)

# Get position at time
position = trajectory.get_position_at(t=25.0)
print(position.x, position.y, position.z)

# Get time bounds
t_start, t_end = trajectory.time_start, trajectory.time_end
```

---

## Conflict Detection

### `ConflictDetector`

Low-level conflict detection engine.

```python
from src.core.conflict_detection import ConflictDetector

detector = ConflictDetector(
    safety_buffer=10.0,
    time_resolution=0.1,
    use_cpa_optimization=True  # Enable CPA for faster detection
)

conflicts, metrics = detector.detect_conflicts(primary_traj, other_trajs)
```

---

### `PredictivePruner`

CPA-based trajectory pair pruning.

```python
from src.core.predictive_pruner import PredictivePruner, PrunerConfig

pruner = PredictivePruner(PrunerConfig(
    safety_buffer=10.0,
    cpa_threshold_multiplier=2.0
))

# Check if pair can be pruned
decision, cpa_points = pruner.analyze_trajectory_pair(primary, other)

if decision == PruningDecision.PRUNE:
    print("Safe to skip detailed check")
elif decision == PruningDecision.CHECK:
    print("Detailed check required")
```

---

## Visualization

### `TrajectoryVisualizer`

2D and 3D visualization.

```python
from src.simulation.visualizer import TrajectoryVisualizer

viz = TrajectoryVisualizer(safety_buffer=10.0)

# 2D plot
viz.plot_2d(primary, others, conflicts, output_path="plot_2d.png")

# 3D plot
viz.plot_3d(primary, others, conflicts, output_path="plot_3d.png")

# Animation
viz.create_animation(primary, others, conflicts, output_path="anim.gif")
```

---

### `Visualizer4D`

Advanced 4D visualization with video output.

```python
from src.simulation.visualizer_4d import Visualizer4D, Visualizer4DConfig

viz4d = Visualizer4D(Visualizer4DConfig(
    animation_fps=24,
    animation_duration=10.0
))

# Time-colored trajectories
viz4d.plot_time_colored_trajectories(primary, others, output_path="4d.png")

# Proximity heatmap
viz4d.plot_proximity_heatmap(primary, others, safety_buffer=10.0, output_path="heat.png")

# MP4 video
viz4d.create_4d_video(primary, others, output_path="video.mp4")

# GIF animation
viz4d.create_4d_animation(primary, others, output_path="anim.gif")
```

---

## Reporting

### `HTMLReportGenerator`

Generate self-contained HTML reports.

```python
from src.reporting.html_report import HTMLReportGenerator, ReportConfig

generator = HTMLReportGenerator(ReportConfig(
    title="UAV Deconfliction Report",
    company_name="Operations Center",
    include_metrics=True
))

# Generate report
generator.generate_report(
    results,                    # List of result dictionaries
    "output/report.html",       # Output path
    image_paths={"scenario1": "path/to/image.png"}  # Optional images
)
```

---

### `ExecutiveSummaryGenerator`

Generate dashboard images.

```python
from src.reporting.executive_summary import ExecutiveSummaryGenerator, SummaryConfig

generator = ExecutiveSummaryGenerator(SummaryConfig(
    title="Mission Deconfliction",
    figsize=(16, 10),
    dpi=150
))

# Generate dashboard
generator.generate_dashboard(results, "output/dashboard.png")

# Generate multi-page report
paths = generator.generate_multi_page_report(results, "output/", prefix="report")
```

---

## Utilities

### Path Generators

```python
from src.utils.helpers import (
    generate_straight_path,
    generate_circular_path,
    generate_helix_path,
    generate_figure_eight_path,
    generate_grid_survey_path
)

# Straight line
path = generate_straight_path(
    start=(0, 0, 50),
    end=(100, 100, 50),
    num_waypoints=5
)

# Circular patrol
path = generate_circular_path(
    center=(500, 500, 100),
    radius=50,
    num_waypoints=12,
    clockwise=False
)

# Helix/spiral
path = generate_helix_path(
    center=(0, 0, 0),
    radius=20,
    height=100,
    num_waypoints=20,
    turns=3,
    ascending=True
)

# Figure-eight
path = generate_figure_eight_path(
    center=(500, 500, 75),
    width=200,
    height=100,
    num_waypoints=16
)

# Grid survey (lawn-mower)
path = generate_grid_survey_path(
    corner=(0, 0, 100),
    width=500,
    length=300,
    num_passes=10
)
```

---

### Scenario I/O

```python
from src.utils.helpers import load_scenario, save_scenario

# Save scenario to JSON
save_scenario(
    "scenarios/my_scenario.json",
    primary_mission,
    other_flights,
    name="My Scenario",
    description="Test scenario"
)

# Load scenario from JSON
primary, others = load_scenario("scenarios/my_scenario.json")
```

---

### Mission Statistics

```python
from src.utils.helpers import calculate_mission_stats

stats = calculate_mission_stats(mission)

print(f"Total distance: {stats['total_distance_m']:.1f}m")
print(f"Duration: {stats['duration_s']:.1f}s")
print(f"Average speed: {stats['average_speed_ms']:.1f}m/s")
print(f"Altitude range: {stats['min_altitude_m']}-{stats['max_altitude_m']}m")
```

---

### Export Functions

```python
from src.utils.helpers import export_results_csv, print_conflict_report

# Export to CSV
export_results_csv(results, "output/results.csv")

# Print formatted report
print_conflict_report(result)
```

---

## Error Handling

All methods may raise:
- `ValueError` - Invalid input parameters
- `TypeError` - Wrong parameter types
- `FileNotFoundError` - File I/O errors

Example:
```python
try:
    result = service.check_mission(mission, others)
except ValueError as e:
    print(f"Invalid input: {e}")
```
