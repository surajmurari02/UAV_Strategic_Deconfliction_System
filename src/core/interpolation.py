"""
Interpolation module for UAV trajectory calculations.

This module provides functions for linear interpolation between waypoints,
enabling continuous position calculation at any time point along a trajectory.

The interpolation approach uses:
- Linear interpolation between consecutive waypoints
- Distance-proportional time distribution for missions without explicit timestamps
- Explicit timestamp-based interpolation for simulated flights
"""

from __future__ import annotations

from typing import Tuple, List, Optional
from dataclasses import dataclass
import math

from .models import Waypoint


@dataclass(frozen=True)
class InterpolationSegment:
    """
    Represents a single segment between two waypoints with timing information.

    Attributes:
        start_waypoint: Starting waypoint of the segment
        end_waypoint: Ending waypoint of the segment
        start_time: Time when drone departs start_waypoint
        end_time: Time when drone arrives at end_waypoint
    """
    start_waypoint: Waypoint
    end_waypoint: Waypoint
    start_time: float
    end_time: float

    @property
    def duration(self) -> float:
        """Duration of this segment in seconds."""
        return self.end_time - self.start_time

    @property
    def distance(self) -> float:
        """3D distance of this segment in meters."""
        return self.start_waypoint.distance_to(self.end_waypoint)

    @property
    def speed(self) -> float:
        """Average speed during this segment in meters/second."""
        if self.duration == 0:
            return 0.0
        return self.distance / self.duration

    def contains_time(self, t: float) -> bool:
        """Check if time t falls within this segment."""
        return self.start_time <= t <= self.end_time


def lerp(a: float, b: float, t: float) -> float:
    """
    Linear interpolation between two values.

    Args:
        a: Start value
        b: End value
        t: Interpolation factor (0.0 to 1.0)

    Returns:
        Interpolated value: a + t * (b - a)
    """
    return a + t * (b - a)


def clamp(value: float, min_val: float, max_val: float) -> float:
    """
    Clamp a value to a range.

    Args:
        value: Value to clamp
        min_val: Minimum allowed value
        max_val: Maximum allowed value

    Returns:
        Clamped value
    """
    return max(min_val, min(max_val, value))


def interpolate_position(
    start: Waypoint,
    end: Waypoint,
    t: float
) -> Tuple[float, float, float]:
    """
    Linearly interpolate position between two waypoints.

    Args:
        start: Starting waypoint
        end: Ending waypoint
        t: Interpolation factor (0.0 = start, 1.0 = end)

    Returns:
        Tuple of (x, y, z) coordinates at interpolated position
    """
    # Clamp t to valid range to handle floating point edge cases
    t = clamp(t, 0.0, 1.0)

    return (
        lerp(start.x, end.x, t),
        lerp(start.y, end.y, t),
        lerp(start.z, end.z, t)
    )


def interpolate_waypoint(
    start: Waypoint,
    end: Waypoint,
    t: float,
    timestamp: Optional[float] = None
) -> Waypoint:
    """
    Create a new waypoint by interpolating between two waypoints.

    Args:
        start: Starting waypoint
        end: Ending waypoint
        t: Interpolation factor (0.0 = start, 1.0 = end)
        timestamp: Optional timestamp for the new waypoint

    Returns:
        New Waypoint at interpolated position
    """
    x, y, z = interpolate_position(start, end, t)
    return Waypoint(x=x, y=y, z=z, timestamp=timestamp)


def calculate_segment_distances(waypoints: List[Waypoint]) -> List[float]:
    """
    Calculate the distance of each segment between consecutive waypoints.

    Args:
        waypoints: List of waypoints

    Returns:
        List of segment distances (length = len(waypoints) - 1)
    """
    if len(waypoints) < 2:
        return []

    return [
        waypoints[i].distance_to(waypoints[i + 1])
        for i in range(len(waypoints) - 1)
    ]


def calculate_cumulative_distances(waypoints: List[Waypoint]) -> List[float]:
    """
    Calculate cumulative distances along the path.

    Args:
        waypoints: List of waypoints

    Returns:
        List of cumulative distances from start (first element is always 0.0)
    """
    if len(waypoints) == 0:
        return []

    segment_distances = calculate_segment_distances(waypoints)
    cumulative = [0.0]

    for dist in segment_distances:
        cumulative.append(cumulative[-1] + dist)

    return cumulative


def distribute_timestamps_by_distance(
    waypoints: List[Waypoint],
    start_time: float,
    end_time: float
) -> List[float]:
    """
    Distribute timestamps across waypoints proportional to segment distances.

    This assumes constant speed throughout the mission, distributing the total
    mission time proportionally based on the distance of each segment.

    Args:
        waypoints: List of waypoints (at least 1)
        start_time: Mission start time
        end_time: Mission end time

    Returns:
        List of timestamps, one per waypoint
    """
    if len(waypoints) == 0:
        return []

    if len(waypoints) == 1:
        return [start_time]

    total_duration = end_time - start_time
    cumulative_distances = calculate_cumulative_distances(waypoints)
    total_distance = cumulative_distances[-1]

    if total_distance == 0:
        # All waypoints at same location - distribute time evenly
        n = len(waypoints)
        return [start_time + (i / (n - 1)) * total_duration for i in range(n)]

    # Distribute time proportionally to distance traveled
    timestamps = []
    for cum_dist in cumulative_distances:
        fraction = cum_dist / total_distance
        timestamps.append(start_time + fraction * total_duration)

    return timestamps


def create_segments_from_waypoints(
    waypoints: List[Waypoint],
    timestamps: List[float]
) -> List[InterpolationSegment]:
    """
    Create interpolation segments from waypoints and their timestamps.

    Args:
        waypoints: List of waypoints
        timestamps: List of timestamps (same length as waypoints)

    Returns:
        List of InterpolationSegments
    """
    if len(waypoints) != len(timestamps):
        raise ValueError("waypoints and timestamps must have same length")

    if len(waypoints) < 2:
        return []

    segments = []
    for i in range(len(waypoints) - 1):
        segments.append(InterpolationSegment(
            start_waypoint=waypoints[i],
            end_waypoint=waypoints[i + 1],
            start_time=timestamps[i],
            end_time=timestamps[i + 1]
        ))

    return segments


def find_segment_at_time(
    segments: List[InterpolationSegment],
    t: float
) -> Optional[InterpolationSegment]:
    """
    Find the segment that contains a given time.

    Uses binary search for efficiency with many segments.

    Args:
        segments: List of non-overlapping, sorted segments
        t: Time to look up

    Returns:
        The segment containing time t, or None if t is outside all segments
    """
    if not segments:
        return None

    # Check bounds
    if t < segments[0].start_time or t > segments[-1].end_time:
        return None

    # Binary search for efficiency
    left, right = 0, len(segments) - 1

    while left <= right:
        mid = (left + right) // 2
        segment = segments[mid]

        if segment.contains_time(t):
            return segment
        elif t < segment.start_time:
            right = mid - 1
        else:
            left = mid + 1

    # Handle floating point edge case at segment boundaries
    for segment in segments:
        if segment.contains_time(t):
            return segment

    return None


def interpolate_position_at_time(
    segments: List[InterpolationSegment],
    t: float
) -> Optional[Tuple[float, float, float]]:
    """
    Get interpolated position at a specific time.

    Args:
        segments: List of trajectory segments
        t: Time to interpolate at

    Returns:
        (x, y, z) position at time t, or None if t is outside trajectory bounds
    """
    segment = find_segment_at_time(segments, t)
    if segment is None:
        return None

    # Handle zero-duration segment (stationary)
    if segment.duration == 0:
        return segment.start_waypoint.to_tuple()

    # Calculate interpolation factor within segment
    local_t = (t - segment.start_time) / segment.duration

    return interpolate_position(segment.start_waypoint, segment.end_waypoint, local_t)


def sample_trajectory(
    segments: List[InterpolationSegment],
    start_time: float,
    end_time: float,
    resolution: float
) -> List[Tuple[float, Tuple[float, float, float]]]:
    """
    Sample a trajectory at regular time intervals.

    Args:
        segments: List of trajectory segments
        start_time: Start of sampling window
        end_time: End of sampling window
        resolution: Time step between samples in seconds

    Returns:
        List of (time, (x, y, z)) tuples
    """
    if not segments or resolution <= 0:
        return []

    # Clamp to trajectory bounds
    traj_start = segments[0].start_time
    traj_end = segments[-1].end_time

    actual_start = max(start_time, traj_start)
    actual_end = min(end_time, traj_end)

    if actual_start > actual_end:
        return []

    samples = []
    t = actual_start

    while t <= actual_end:
        pos = interpolate_position_at_time(segments, t)
        if pos is not None:
            samples.append((t, pos))
        t += resolution

    # Ensure we include the end point if we didn't land exactly on it
    if samples and samples[-1][0] < actual_end:
        pos = interpolate_position_at_time(segments, actual_end)
        if pos is not None:
            samples.append((actual_end, pos))

    return samples


def calculate_distance_3d(
    pos1: Tuple[float, float, float],
    pos2: Tuple[float, float, float]
) -> float:
    """
    Calculate 3D Euclidean distance between two positions.

    Args:
        pos1: First position (x, y, z)
        pos2: Second position (x, y, z)

    Returns:
        Distance in meters
    """
    return math.sqrt(
        (pos1[0] - pos2[0]) ** 2 +
        (pos1[1] - pos2[1]) ** 2 +
        (pos1[2] - pos2[2]) ** 2
    )


def calculate_distance_2d(
    pos1: Tuple[float, float, float],
    pos2: Tuple[float, float, float]
) -> float:
    """
    Calculate 2D Euclidean distance (ignoring z) between two positions.

    Args:
        pos1: First position (x, y, z)
        pos2: Second position (x, y, z)

    Returns:
        Distance in meters (2D only)
    """
    return math.sqrt(
        (pos1[0] - pos2[0]) ** 2 +
        (pos1[1] - pos2[1]) ** 2
    )


def midpoint(
    pos1: Tuple[float, float, float],
    pos2: Tuple[float, float, float]
) -> Tuple[float, float, float]:
    """
    Calculate the midpoint between two positions.

    Args:
        pos1: First position (x, y, z)
        pos2: Second position (x, y, z)

    Returns:
        Midpoint (x, y, z)
    """
    return (
        (pos1[0] + pos2[0]) / 2,
        (pos1[1] + pos2[1]) / 2,
        (pos1[2] + pos2[2]) / 2
    )
