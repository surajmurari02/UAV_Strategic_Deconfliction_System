# Video Explanation Guide

This document explains how to generate and interpret the 4D visualization videos for the UAV Strategic Deconfliction System.

## Overview

The 4D visualizer creates animated videos showing drone trajectories evolving through time, with conflict detection highlighted visually.

## Generating Videos

### Using Python API

```python
from src.simulation.visualizer_4d import Visualizer4D, Config4D

# Create visualizer
config = Config4D(
    time_step=0.5,
    trail_length=10,
    fps=30,
    dpi=150
)
viz = Visualizer4D(config=config)

# Generate video
viz.create_animation_video(
    primary_trajectory=primary,
    other_trajectories=others,
    output_path="output/animation.mp4",
    duration=10.0
)
```

### Using CLI

```bash
python main.py --visualize --animation --scenario crossing
```

## Video Elements

### 1. Time-Colored Trajectories
- **Color gradient**: Blue (start) → Red (end)
- Each trajectory's color indicates temporal progression
- Helps understand when drones pass through different locations

### 2. Space-Time Projections
The visualizer can generate 2D projections showing how positions change over time:

- **X-T Projection**: Horizontal position vs time
- **Y-T Projection**: Vertical position vs time
- **Z-T Projection**: Altitude vs time

These reveal temporal relationships not visible in standard 3D views.

### 3. Conflict Indicators
- **Red spheres**: Mark locations where safety buffer is violated
- **Dashed lines**: Connect conflicting drone positions
- **Text labels**: Show minimum distance and conflict time

### 4. Trajectory Tubes
Optional 3D tube rendering shows:
- Trajectory path through space
- Safety buffer envelope
- Time progression via color

## Frame-by-Frame Analysis

Each video frame contains:

1. **Current time indicator** (top left)
2. **Active drone positions** (colored markers)
3. **Recent trajectory trails** (fading paths)
4. **Conflict alerts** (highlighted regions)
5. **Distance annotations** (between close drones)

## Interpreting Results

### No Conflict Case
- All trajectories maintain separation
- No red conflict markers appear
- Status shows "CLEAR"

### Conflict Case
- Red markers appear at conflict points
- Connecting lines show which drones conflict
- Time of first/last conflict displayed

### Near Miss Case
- Yellow warning indicators
- Distance values shown at closest approach
- Margin to safety buffer displayed

## Output Formats

### Video Formats
- **MP4** (H.264): Best for sharing, requires FFmpeg
- **GIF**: Fallback format, larger file size
- **Frame sequence**: PNG images for manual inspection

### Static Visualizations
- **2D snapshots**: X-Y plane at specific times
- **3D renders**: Full spatial view
- **Heatmaps**: Proximity over time

## Configuration Options

| Option | Default | Description |
|--------|---------|-------------|
| `time_step` | 0.5s | Animation time increment |
| `trail_length` | 10 | Number of previous positions to show |
| `fps` | 30 | Frames per second |
| `dpi` | 150 | Output resolution |
| `show_projections` | True | Include space-time projections |
| `show_conflicts` | True | Highlight conflict zones |

## Example Scenarios

### Scenario 1: Head-On Collision
Two drones approach from opposite directions. Video shows:
- Initial separation decreasing
- Conflict zone appearing at midpoint
- Minimum distance annotation

### Scenario 2: Crossing Paths
X-pattern intersection. Video shows:
- Trajectories converging at center
- Brief conflict window
- Recovery of separation

### Scenario 3: Parallel Flight
Two drones flying same direction with offset. Video shows:
- Constant separation maintained
- No conflict indicators
- Smooth parallel motion

## Troubleshooting

### FFmpeg Not Found
Install FFmpeg or use GIF fallback:
```bash
apt-get install ffmpeg  # Linux
brew install ffmpeg     # macOS
```

### Video Quality Issues
Increase DPI and resolution:
```python
config = Config4D(dpi=300, figsize=(16, 12))
```

### Animation Too Fast/Slow
Adjust time_step and fps:
```python
config = Config4D(time_step=0.25, fps=60)  # Smoother animation
```

## Best Practices

1. **Use appropriate time resolution**: Match to scenario dynamics
2. **Enable conflict highlighting**: Clearly shows safety violations
3. **Include space-time projections**: Reveals temporal patterns
4. **Add legends and labels**: Makes videos self-explanatory
5. **Test output format**: Ensure target viewers can play the format
