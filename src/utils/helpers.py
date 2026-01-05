"""
Utility functions for the UAV Deconfliction System.

This module provides helper functions for:
- Loading and saving scenario data (JSON format)
- Generating various flight path patterns
- Exporting results to different formats
- Mission statistics calculation
"""

from __future__ import annotations

import csv
import json
import math
from datetime import datetime
from pathlib import Path
from typing import List, Dict, Any, Tuple, Optional

from ..core.models import Waypoint, Mission, Flight, DeconflictionResult


# =============================================================================
# Scenario I/O Functions
# =============================================================================

def load_scenario(file_path: str) -> Tuple[Mission, List[Flight]]:
    """
    Load a scenario from a JSON file.

    Args:
        file_path: Path to the JSON scenario file

    Returns:
        Tuple of (primary_mission, other_flights)

    File format:
    {
        "name": "scenario_name",
        "description": "Description of the scenario",
        "primary": {
            "drone_id": "drone_1",
            "waypoints": [[x, y, z], ...],
            "start_time": 0.0,
            "end_time": 60.0
        },
        "others": [
            {
                "drone_id": "drone_2",
                "waypoints": [[x, y, z, timestamp], ...],
            },
            ...
        ]
    }
    """
    with open(file_path, 'r') as f:
        data = json.load(f)

    primary = _dict_to_mission(data['primary'])
    others = [_dict_to_flight(f) for f in data.get('others', [])]

    return primary, others


def save_scenario(
    file_path: str,
    primary_mission: Mission,
    other_flights: List[Flight],
    name: str = "Unnamed Scenario",
    description: str = ""
) -> str:
    """
    Save a scenario to a JSON file.

    Args:
        file_path: Path to save the JSON file
        primary_mission: The primary drone mission
        other_flights: List of other drone flights
        name: Scenario name
        description: Scenario description

    Returns:
        Path to the saved file
    """
    data = {
        'name': name,
        'description': description,
        'created_at': datetime.now().isoformat(),
        'primary': _mission_to_dict(primary_mission),
        'others': [_flight_to_dict(f) for f in other_flights]
    }

    Path(file_path).parent.mkdir(parents=True, exist_ok=True)

    with open(file_path, 'w') as f:
        json.dump(data, f, indent=2)

    return file_path


def _dict_to_mission(data: Dict[str, Any]) -> Mission:
    """Convert a dictionary to a Mission object."""
    waypoints = [
        Waypoint(x=wp[0], y=wp[1], z=wp[2] if len(wp) > 2 else 0.0)
        for wp in data['waypoints']
    ]

    return Mission(
        drone_id=data['drone_id'],
        waypoints=waypoints,
        start_time=float(data['start_time']),
        end_time=float(data['end_time'])
    )


def _dict_to_flight(data: Dict[str, Any]) -> Flight:
    """Convert a dictionary to a Flight object."""
    waypoints = []
    for wp in data['waypoints']:
        if len(wp) >= 4:
            waypoints.append(Waypoint(x=wp[0], y=wp[1], z=wp[2], timestamp=wp[3]))
        else:
            waypoints.append(Waypoint(x=wp[0], y=wp[1], z=wp[2] if len(wp) > 2 else 0.0))

    return Flight(drone_id=data['drone_id'], waypoints=waypoints)


def _mission_to_dict(mission: Mission) -> Dict[str, Any]:
    """Convert a Mission object to a dictionary."""
    return {
        'drone_id': mission.drone_id,
        'waypoints': [[wp.x, wp.y, wp.z] for wp in mission.waypoints],
        'start_time': mission.start_time,
        'end_time': mission.end_time
    }


def _flight_to_dict(flight: Flight) -> Dict[str, Any]:
    """Convert a Flight object to a dictionary."""
    return {
        'drone_id': flight.drone_id,
        'waypoints': [
            [wp.x, wp.y, wp.z, wp.timestamp] if wp.timestamp else [wp.x, wp.y, wp.z]
            for wp in flight.waypoints
        ]
    }


# =============================================================================
# Mission Creation Helpers
# =============================================================================

def create_mission(
    drone_id: str,
    waypoints: List[Tuple[float, float, float]],
    start_time: float,
    end_time: float
) -> Mission:
    """
    Convenience function to create a Mission from coordinate tuples.

    Args:
        drone_id: Unique identifier for the drone
        waypoints: List of (x, y, z) tuples
        start_time: Mission start time
        end_time: Mission end time

    Returns:
        Mission object

    Example:
        mission = create_mission(
            "drone_1",
            [(0, 0, 50), (100, 100, 50), (200, 50, 50)],
            start_time=0.0,
            end_time=60.0
        )
    """
    wp_objects = [Waypoint(x=w[0], y=w[1], z=w[2]) for w in waypoints]
    return Mission(drone_id, wp_objects, start_time, end_time)


# =============================================================================
# Path Generation Functions
# =============================================================================

def generate_straight_path(
    start: Tuple[float, float, float],
    end: Tuple[float, float, float],
    num_waypoints: int = 2
) -> List[Waypoint]:
    """
    Generate waypoints along a straight line.

    Args:
        start: Starting point (x, y, z)
        end: Ending point (x, y, z)
        num_waypoints: Number of waypoints to generate

    Returns:
        List of Waypoint objects

    Example:
        path = generate_straight_path((0, 0, 50), (100, 100, 50), num_waypoints=5)
    """
    waypoints = []
    for i in range(num_waypoints):
        t = i / (num_waypoints - 1) if num_waypoints > 1 else 0
        x = start[0] + t * (end[0] - start[0])
        y = start[1] + t * (end[1] - start[1])
        z = start[2] + t * (end[2] - start[2])
        waypoints.append(Waypoint(x, y, z))
    return waypoints


def generate_circular_path(
    center: Tuple[float, float, float],
    radius: float,
    num_waypoints: int = 8,
    start_angle: float = 0.0,
    clockwise: bool = False
) -> List[Waypoint]:
    """
    Generate waypoints along a circular path.

    Args:
        center: Center point (x, y, z)
        radius: Radius of the circle
        num_waypoints: Number of waypoints
        start_angle: Starting angle in radians
        clockwise: If True, generate path clockwise

    Returns:
        List of Waypoint objects

    Example:
        # Create a circular patrol pattern at 100m altitude
        path = generate_circular_path((500, 500, 100), radius=50, num_waypoints=12)
    """
    waypoints = []
    direction = -1 if clockwise else 1

    for i in range(num_waypoints):
        angle = start_angle + direction * (2 * math.pi * i / num_waypoints)
        x = center[0] + radius * math.cos(angle)
        y = center[1] + radius * math.sin(angle)
        z = center[2]
        waypoints.append(Waypoint(x, y, z))

    return waypoints


def generate_helix_path(
    center: Tuple[float, float, float],
    radius: float,
    height: float,
    num_waypoints: int = 16,
    turns: float = 2.0,
    ascending: bool = True
) -> List[Waypoint]:
    """
    Generate waypoints along a helical (spiral) path.

    Useful for modeling drone ascent/descent patterns.

    Args:
        center: Center point at base of helix (x, y, z)
        radius: Radius of the helix
        height: Total vertical height to cover
        num_waypoints: Number of waypoints
        turns: Number of complete rotations
        ascending: If True, spiral upward; if False, spiral downward

    Returns:
        List of Waypoint objects

    Example:
        # Spiral ascent from ground to 100m
        path = generate_helix_path((0, 0, 0), radius=20, height=100, turns=3)
    """
    waypoints = []
    z_direction = 1 if ascending else -1

    for i in range(num_waypoints):
        t = i / (num_waypoints - 1) if num_waypoints > 1 else 0
        angle = 2 * math.pi * turns * t
        x = center[0] + radius * math.cos(angle)
        y = center[1] + radius * math.sin(angle)
        z = center[2] + z_direction * height * t
        waypoints.append(Waypoint(x, y, z))

    return waypoints


def generate_figure_eight_path(
    center: Tuple[float, float, float],
    width: float,
    height: float,
    num_waypoints: int = 16
) -> List[Waypoint]:
    """
    Generate waypoints along a figure-eight pattern.

    Useful for modeling survey or patrol patterns.

    Args:
        center: Center point of the figure-eight (x, y, z)
        width: Total width of the pattern
        height: Total height of the pattern
        num_waypoints: Number of waypoints

    Returns:
        List of Waypoint objects

    Example:
        # Figure-eight survey pattern
        path = generate_figure_eight_path((500, 500, 75), width=200, height=100)
    """
    waypoints = []
    a = width / 2  # Semi-major axis
    b = height / 2  # Semi-minor axis

    for i in range(num_waypoints):
        t = 2 * math.pi * i / num_waypoints
        # Lemniscate of Bernoulli (figure-eight)
        denom = 1 + math.sin(t) ** 2
        x = center[0] + a * math.cos(t) / denom
        y = center[1] + b * math.sin(t) * math.cos(t) / denom
        z = center[2]
        waypoints.append(Waypoint(x, y, z))

    return waypoints


def generate_grid_survey_path(
    corner: Tuple[float, float, float],
    width: float,
    length: float,
    num_passes: int = 5,
    altitude: Optional[float] = None
) -> List[Waypoint]:
    """
    Generate waypoints for a grid survey pattern (lawn-mower pattern).

    Args:
        corner: Bottom-left corner of the survey area (x, y, z)
        width: Width of the survey area (x-direction)
        length: Length of the survey area (y-direction)
        num_passes: Number of parallel passes
        altitude: Optional altitude override (uses corner z if None)

    Returns:
        List of Waypoint objects

    Example:
        # Survey a 500m x 300m area with 10 passes
        path = generate_grid_survey_path((0, 0, 100), width=500, length=300, num_passes=10)
    """
    waypoints = []
    z = altitude if altitude is not None else corner[2]
    spacing = width / (num_passes - 1) if num_passes > 1 else width

    for i in range(num_passes):
        x = corner[0] + i * spacing
        if i % 2 == 0:
            # Forward pass
            waypoints.append(Waypoint(x, corner[1], z))
            waypoints.append(Waypoint(x, corner[1] + length, z))
        else:
            # Reverse pass
            waypoints.append(Waypoint(x, corner[1] + length, z))
            waypoints.append(Waypoint(x, corner[1], z))

    return waypoints


# =============================================================================
# Export Functions
# =============================================================================

def export_results_csv(
    results: List[Dict[str, Any]],
    output_path: str,
    include_conflicts: bool = True
) -> str:
    """
    Export deconfliction results to a CSV file.

    Args:
        results: List of result dictionaries
        output_path: Path to save the CSV file
        include_conflicts: Whether to include detailed conflict info

    Returns:
        Path to the saved file

    Example:
        export_results_csv(all_results, "output/results.csv")
    """
    Path(output_path).parent.mkdir(parents=True, exist_ok=True)

    with open(output_path, 'w', newline='') as f:
        if not results:
            return output_path

        # Determine fieldnames from first result
        fieldnames = ['scenario_name', 'status', 'passed', 'conflict_count',
                      'checked_flights', 'execution_time_ms']

        if include_conflicts:
            fieldnames.extend(['conflicting_drones', 'conflict_times'])

        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()

        for r in results:
            result_data = r.get('result', {})
            row = {
                'scenario_name': r.get('scenario_name', ''),
                'status': result_data.get('status', ''),
                'passed': r.get('passed', ''),
                'conflict_count': result_data.get('conflict_count', 0),
                'checked_flights': result_data.get('checked_flights', 0),
                'execution_time_ms': result_data.get('performance', {}).get('execution_time_ms', 0)
            }

            if include_conflicts:
                conflicts = result_data.get('conflicts', [])
                row['conflicting_drones'] = ', '.join(
                    c.get('conflicting_drone_id', '') for c in conflicts
                )
                row['conflict_times'] = ', '.join(
                    f"{c.get('conflict_time_start', 0):.1f}s" for c in conflicts
                )

            writer.writerow(row)

    return output_path


# =============================================================================
# Statistics Functions
# =============================================================================

def calculate_mission_stats(mission: Mission) -> Dict[str, Any]:
    """
    Calculate statistics about a mission.

    Args:
        mission: Mission object

    Returns:
        Dictionary with mission statistics

    Example:
        stats = calculate_mission_stats(my_mission)
        print(f"Total distance: {stats['total_distance_m']:.1f}m")
    """
    if not mission.waypoints or len(mission.waypoints) < 2:
        return {
            'total_distance_m': 0.0,
            'horizontal_distance_m': 0.0,
            'vertical_distance_m': 0.0,
            'num_waypoints': len(mission.waypoints),
            'duration_s': mission.end_time - mission.start_time,
            'average_speed_ms': 0.0,
            'max_altitude_m': mission.waypoints[0].z if mission.waypoints else 0.0,
            'min_altitude_m': mission.waypoints[0].z if mission.waypoints else 0.0
        }

    total_dist = 0.0
    horizontal_dist = 0.0
    vertical_dist = 0.0
    altitudes = []

    for i in range(len(mission.waypoints) - 1):
        wp1 = mission.waypoints[i]
        wp2 = mission.waypoints[i + 1]

        dx = wp2.x - wp1.x
        dy = wp2.y - wp1.y
        dz = wp2.z - wp1.z

        # 3D distance
        segment_dist = math.sqrt(dx**2 + dy**2 + dz**2)
        total_dist += segment_dist

        # Horizontal distance
        h_dist = math.sqrt(dx**2 + dy**2)
        horizontal_dist += h_dist

        # Vertical distance
        vertical_dist += abs(dz)

        altitudes.append(wp1.z)

    altitudes.append(mission.waypoints[-1].z)

    duration = mission.end_time - mission.start_time
    avg_speed = total_dist / duration if duration > 0 else 0.0

    return {
        'total_distance_m': total_dist,
        'horizontal_distance_m': horizontal_dist,
        'vertical_distance_m': vertical_dist,
        'num_waypoints': len(mission.waypoints),
        'duration_s': duration,
        'average_speed_ms': avg_speed,
        'max_altitude_m': max(altitudes),
        'min_altitude_m': min(altitudes),
        'altitude_range_m': max(altitudes) - min(altitudes)
    }


def print_conflict_report(result: DeconflictionResult) -> None:
    """
    Print a formatted conflict report to console.

    Args:
        result: DeconflictionResult object
    """
    print("\n" + "=" * 60)
    print("  UAV DECONFLICTION REPORT")
    print("=" * 60)

    status_color = "\033[92m" if result.is_clear else "\033[91m"
    reset = "\033[0m"

    print(f"\n  Status: {status_color}{result.status.value}{reset}")
    print(f"  Flights Checked: {result.checked_flights}")
    print(f"  Safety Buffer: {result.safety_buffer}m")

    if result.has_conflicts:
        print(f"\n  {result.conflict_count} CONFLICT(S) DETECTED:")
        print("-" * 60)

        for i, conflict in enumerate(result.conflicts, 1):
            print(f"\n  Conflict #{i}")
            print(f"    Drone: {conflict.conflicting_drone_id}")
            print(f"    Time: {conflict.conflict_time_start:.2f}s - {conflict.conflict_time_end:.2f}s")
            print(f"    Location: ({conflict.conflict_location[0]:.1f}, "
                  f"{conflict.conflict_location[1]:.1f}, "
                  f"{conflict.conflict_location[2]:.1f})")
            print(f"    Min Separation: {conflict.min_separation_distance:.2f}m")
    else:
        print("\n  No conflicts detected - Mission is CLEAR for execution")

    if result.performance:
        print("\n" + "-" * 60)
        print("  Performance Metrics:")
        print(f"    Execution Time: {result.performance.execution_time_ms:.2f}ms")
        print(f"    Speedup Factor: {result.performance.speedup_factor:.2f}x")

    print("\n" + "=" * 60)
