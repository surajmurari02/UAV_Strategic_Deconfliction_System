"""
Trajectory module for UAV path representation and operations.

This module provides the Trajectory class which wraps waypoint sequences
with interpolation capabilities, enabling continuous position queries
at any time point.

Trajectories can be created from:
- Mission objects (with time-proportional distribution)
- Flight objects (with explicit timestamps)
"""

from __future__ import annotations

from typing import List, Tuple, Optional
from dataclasses import dataclass

from .models import Mission, Flight, Waypoint, TimeWindow
from .interpolation import (
    InterpolationSegment,
    create_segments_from_waypoints,
    distribute_timestamps_by_distance,
    interpolate_position_at_time,
    sample_trajectory,
    calculate_distance_3d,
    midpoint
)


@dataclass
class Trajectory:
    """
    Represents a continuous trajectory through 3D space over time.

    The trajectory is defined by segments between waypoints with timestamps,
    enabling position interpolation at any time point within the trajectory's
    time bounds.

    Attributes:
        drone_id: Identifier of the drone this trajectory belongs to
        waypoints: List of waypoints defining the path
        timestamps: List of timestamps corresponding to each waypoint
        segments: Pre-computed interpolation segments
    """
    drone_id: str
    waypoints: List[Waypoint]
    timestamps: List[float]
    segments: List[InterpolationSegment]

    @property
    def start_time(self) -> float:
        """Start time of the trajectory."""
        if not self.timestamps:
            return 0.0
        return self.timestamps[0]

    @property
    def end_time(self) -> float:
        """End time of the trajectory."""
        if not self.timestamps:
            return 0.0
        return self.timestamps[-1]

    @property
    def duration(self) -> float:
        """Total duration of the trajectory in seconds."""
        return self.end_time - self.start_time

    @property
    def time_window(self) -> TimeWindow:
        """Time window of the trajectory."""
        return TimeWindow(self.start_time, self.end_time)

    @property
    def total_distance(self) -> float:
        """Total path distance in meters."""
        return sum(seg.distance for seg in self.segments)

    @property
    def average_speed(self) -> float:
        """Average speed in meters/second."""
        if self.duration == 0:
            return 0.0
        return self.total_distance / self.duration

    @property
    def waypoint_count(self) -> int:
        """Number of waypoints in the trajectory."""
        return len(self.waypoints)

    @property
    def segment_count(self) -> int:
        """Number of segments in the trajectory."""
        return len(self.segments)

    @property
    def is_stationary(self) -> bool:
        """Returns True if trajectory has a single waypoint (hovering)."""
        return len(self.waypoints) == 1

    @property
    def bounding_box(self) -> Tuple[Tuple[float, float, float], Tuple[float, float, float]]:
        """
        Calculate the 3D bounding box of the trajectory.

        Returns:
            Tuple of (min_corner, max_corner) where each is (x, y, z)
        """
        if not self.waypoints:
            return ((0, 0, 0), (0, 0, 0))

        xs = [wp.x for wp in self.waypoints]
        ys = [wp.y for wp in self.waypoints]
        zs = [wp.z for wp in self.waypoints]

        return (
            (min(xs), min(ys), min(zs)),
            (max(xs), max(ys), max(zs))
        )

    def get_position_at_time(self, t: float) -> Optional[Tuple[float, float, float]]:
        """
        Get the interpolated position at a specific time.

        Args:
            t: Time to query

        Returns:
            (x, y, z) position at time t, or None if t is outside bounds
        """
        # Handle stationary (single waypoint) trajectory
        if self.is_stationary:
            if self.start_time <= t <= self.end_time:
                return self.waypoints[0].to_tuple()
            return None

        return interpolate_position_at_time(self.segments, t)

    def get_position_at_time_clamped(self, t: float) -> Tuple[float, float, float]:
        """
        Get position at time, clamping to trajectory bounds.

        Unlike get_position_at_time, this never returns None.

        Args:
            t: Time to query

        Returns:
            (x, y, z) position, clamped to trajectory bounds
        """
        if t <= self.start_time:
            return self.waypoints[0].to_tuple()
        if t >= self.end_time:
            return self.waypoints[-1].to_tuple()

        pos = self.get_position_at_time(t)
        if pos is None:
            # Fallback (shouldn't happen if bounds are respected)
            return self.waypoints[-1].to_tuple()
        return pos

    def sample(
        self,
        start_time: Optional[float] = None,
        end_time: Optional[float] = None,
        resolution: float = 0.1
    ) -> List[Tuple[float, Tuple[float, float, float]]]:
        """
        Sample the trajectory at regular time intervals.

        Args:
            start_time: Start of sampling window (defaults to trajectory start)
            end_time: End of sampling window (defaults to trajectory end)
            resolution: Time step between samples in seconds

        Returns:
            List of (time, (x, y, z)) tuples
        """
        if start_time is None:
            start_time = self.start_time
        if end_time is None:
            end_time = self.end_time

        # Handle stationary trajectory
        if self.is_stationary:
            samples = []
            t = max(start_time, self.start_time)
            actual_end = min(end_time, self.end_time)
            pos = self.waypoints[0].to_tuple()

            while t <= actual_end:
                samples.append((t, pos))
                t += resolution

            if samples and samples[-1][0] < actual_end:
                samples.append((actual_end, pos))

            return samples

        return sample_trajectory(self.segments, start_time, end_time, resolution)

    def get_waypoints_as_tuples(self) -> List[Tuple[float, float, float]]:
        """Return all waypoints as (x, y, z) tuples."""
        return [wp.to_tuple() for wp in self.waypoints]

    def get_waypoints_2d(self) -> List[Tuple[float, float]]:
        """Return all waypoints as (x, y) tuples for 2D plotting."""
        return [wp.to_2d_tuple() for wp in self.waypoints]

    def get_timed_waypoints(self) -> List[Tuple[float, Tuple[float, float, float]]]:
        """Return waypoints with their timestamps."""
        return list(zip(self.timestamps, self.get_waypoints_as_tuples()))

    def temporal_overlap_with(self, other: Trajectory) -> Optional[TimeWindow]:
        """
        Calculate the temporal overlap with another trajectory.

        Args:
            other: Another trajectory

        Returns:
            TimeWindow of overlap, or None if no overlap
        """
        return self.time_window.intersection(other.time_window)

    def has_temporal_overlap_with(self, other: Trajectory) -> bool:
        """Check if there is temporal overlap with another trajectory."""
        return self.time_window.overlaps(other.time_window)

    @classmethod
    def from_mission(cls, mission: Mission) -> Trajectory:
        """
        Create a Trajectory from a Mission.

        Time is distributed across waypoints proportionally to segment distances,
        assuming constant speed.

        Args:
            mission: The mission to convert

        Returns:
            Trajectory representing the mission
        """
        waypoints = list(mission.waypoints)
        timestamps = distribute_timestamps_by_distance(
            waypoints,
            mission.start_time,
            mission.end_time
        )
        segments = create_segments_from_waypoints(waypoints, timestamps)

        return cls(
            drone_id=mission.drone_id,
            waypoints=waypoints,
            timestamps=timestamps,
            segments=segments
        )

    @classmethod
    def from_flight(cls, flight: Flight) -> Trajectory:
        """
        Create a Trajectory from a Flight.

        Uses the explicit timestamps from the flight waypoints.

        Args:
            flight: The flight to convert

        Returns:
            Trajectory representing the flight
        """
        waypoints = list(flight.waypoints)
        timestamps = [wp.timestamp for wp in waypoints]
        segments = create_segments_from_waypoints(waypoints, timestamps)

        return cls(
            drone_id=flight.drone_id,
            waypoints=waypoints,
            timestamps=timestamps,
            segments=segments
        )

    @classmethod
    def from_waypoints_and_timestamps(
        cls,
        drone_id: str,
        waypoints: List[Waypoint],
        timestamps: List[float]
    ) -> Trajectory:
        """
        Create a Trajectory from explicit waypoints and timestamps.

        Args:
            drone_id: Drone identifier
            waypoints: List of waypoints
            timestamps: List of timestamps (same length as waypoints)

        Returns:
            New Trajectory
        """
        if len(waypoints) != len(timestamps):
            raise ValueError("waypoints and timestamps must have same length")

        segments = create_segments_from_waypoints(waypoints, timestamps)

        return cls(
            drone_id=drone_id,
            waypoints=waypoints,
            timestamps=timestamps,
            segments=segments
        )


@dataclass
class TrajectoryPair:
    """
    Represents a pair of trajectories for comparison.

    Utility class for conflict detection operations.
    """
    primary: Trajectory
    other: Trajectory

    @property
    def temporal_overlap(self) -> Optional[TimeWindow]:
        """Get the temporal overlap between trajectories, if any."""
        return self.primary.temporal_overlap_with(self.other)

    @property
    def has_temporal_overlap(self) -> bool:
        """Check if there is temporal overlap."""
        return self.primary.has_temporal_overlap_with(self.other)

    def get_distance_at_time(self, t: float) -> Optional[float]:
        """
        Get the 3D distance between trajectories at a specific time.

        Args:
            t: Time to check

        Returns:
            Distance in meters, or None if either trajectory has no position at t
        """
        pos1 = self.primary.get_position_at_time(t)
        pos2 = self.other.get_position_at_time(t)

        if pos1 is None or pos2 is None:
            return None

        return calculate_distance_3d(pos1, pos2)

    def get_positions_at_time(
        self,
        t: float
    ) -> Optional[Tuple[Tuple[float, float, float], Tuple[float, float, float]]]:
        """
        Get positions of both trajectories at a specific time.

        Args:
            t: Time to check

        Returns:
            Tuple of (primary_pos, other_pos), or None if unavailable
        """
        pos1 = self.primary.get_position_at_time(t)
        pos2 = self.other.get_position_at_time(t)

        if pos1 is None or pos2 is None:
            return None

        return (pos1, pos2)

    def get_midpoint_at_time(self, t: float) -> Optional[Tuple[float, float, float]]:
        """
        Get the midpoint between both trajectories at a specific time.

        Args:
            t: Time to check

        Returns:
            Midpoint (x, y, z), or None if unavailable
        """
        positions = self.get_positions_at_time(t)
        if positions is None:
            return None
        return midpoint(positions[0], positions[1])


def create_trajectory_pairs(
    primary: Trajectory,
    others: List[Trajectory]
) -> List[TrajectoryPair]:
    """
    Create trajectory pairs for conflict detection.

    Args:
        primary: The primary trajectory
        others: List of other trajectories to compare against

    Returns:
        List of TrajectoryPair objects
    """
    return [TrajectoryPair(primary=primary, other=other) for other in others]
