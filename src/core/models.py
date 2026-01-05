"""
Core data models for UAV Strategic Deconfliction System.

This module defines the fundamental data structures used throughout the system
for representing waypoints, missions, flights, and conflict information.

All models are designed to be:
- Immutable where appropriate (using frozen dataclasses)
- JSON-serializable for API responses
- Type-safe with full type annotations
"""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum
from typing import List, Optional, Tuple, Dict, Any
import math


class DeconflictionStatus(Enum):
    """Status result of a deconfliction check."""
    CLEAR = "CLEAR"
    CONFLICT = "CONFLICT"


@dataclass(frozen=True)
class Waypoint:
    """
    Represents a single waypoint in 3D space with optional timestamp.

    Attributes:
        x: X coordinate in meters
        y: Y coordinate in meters
        z: Z coordinate (altitude) in meters, defaults to 0.0 for 2D operations
        timestamp: Optional timestamp in seconds (used for simulated flights)
    """
    x: float
    y: float
    z: float = 0.0
    timestamp: Optional[float] = None

    def to_tuple(self) -> Tuple[float, float, float]:
        """Return position as (x, y, z) tuple."""
        return (self.x, self.y, self.z)

    def to_2d_tuple(self) -> Tuple[float, float]:
        """Return position as (x, y) tuple for 2D operations."""
        return (self.x, self.y)

    def distance_to(self, other: Waypoint) -> float:
        """
        Calculate 3D Euclidean distance to another waypoint.

        Args:
            other: The other waypoint to measure distance to

        Returns:
            Distance in meters
        """
        return math.sqrt(
            (self.x - other.x) ** 2 +
            (self.y - other.y) ** 2 +
            (self.z - other.z) ** 2
        )

    def distance_2d_to(self, other: Waypoint) -> float:
        """
        Calculate 2D Euclidean distance (ignoring altitude) to another waypoint.

        Args:
            other: The other waypoint to measure distance to

        Returns:
            Distance in meters (2D only)
        """
        return math.sqrt(
            (self.x - other.x) ** 2 +
            (self.y - other.y) ** 2
        )

    def to_dict(self) -> Dict[str, Any]:
        """Convert to JSON-serializable dictionary."""
        result = {"x": self.x, "y": self.y, "z": self.z}
        if self.timestamp is not None:
            result["timestamp"] = self.timestamp
        return result

    @classmethod
    def from_dict(cls, data: Dict[str, Any]) -> Waypoint:
        """Create Waypoint from dictionary."""
        return cls(
            x=float(data["x"]),
            y=float(data["y"]),
            z=float(data.get("z", 0.0)),
            timestamp=data.get("timestamp")
        )


@dataclass(frozen=True)
class Mission:
    """
    Represents a primary drone mission with waypoints and time window.

    The mission is defined by an ordered sequence of waypoints that the drone
    must visit, and a time window during which the entire mission must be completed.

    Attributes:
        drone_id: Unique identifier for the drone
        waypoints: Ordered list of waypoints defining the route
        start_time: Mission start time in seconds
        end_time: Mission end time in seconds
    """
    drone_id: str
    waypoints: Tuple[Waypoint, ...]  # Use tuple for immutability
    start_time: float
    end_time: float

    def __post_init__(self):
        """Validate mission parameters."""
        if len(self.waypoints) == 0:
            raise ValueError("Mission must have at least one waypoint")
        if self.end_time <= self.start_time:
            raise ValueError("Mission end_time must be greater than start_time")

    @property
    def duration(self) -> float:
        """Total mission duration in seconds."""
        return self.end_time - self.start_time

    @property
    def total_distance(self) -> float:
        """Total distance of the mission path in meters."""
        if len(self.waypoints) < 2:
            return 0.0
        return sum(
            self.waypoints[i].distance_to(self.waypoints[i + 1])
            for i in range(len(self.waypoints) - 1)
        )

    def to_dict(self) -> Dict[str, Any]:
        """Convert to JSON-serializable dictionary."""
        return {
            "drone_id": self.drone_id,
            "waypoints": [wp.to_dict() for wp in self.waypoints],
            "start_time": self.start_time,
            "end_time": self.end_time
        }

    @classmethod
    def from_dict(cls, data: Dict[str, Any]) -> Mission:
        """Create Mission from dictionary."""
        return cls(
            drone_id=data["drone_id"],
            waypoints=tuple(Waypoint.from_dict(wp) for wp in data["waypoints"]),
            start_time=float(data["start_time"]),
            end_time=float(data["end_time"])
        )

    @classmethod
    def from_waypoint_list(
        cls,
        drone_id: str,
        waypoints: List[Waypoint],
        start_time: float,
        end_time: float
    ) -> Mission:
        """Create Mission from a list of waypoints (convenience constructor)."""
        return cls(
            drone_id=drone_id,
            waypoints=tuple(waypoints),
            start_time=start_time,
            end_time=end_time
        )


@dataclass(frozen=True)
class Flight:
    """
    Represents a simulated drone flight with explicit timestamps per waypoint.

    Unlike Mission, Flight has explicit timestamps for each waypoint, allowing
    precise specification of when the drone will be at each location.

    Attributes:
        drone_id: Unique identifier for the drone
        waypoints: Ordered list of waypoints with timestamps
    """
    drone_id: str
    waypoints: Tuple[Waypoint, ...]  # Use tuple for immutability

    def __post_init__(self):
        """Validate flight parameters."""
        if len(self.waypoints) == 0:
            raise ValueError("Flight must have at least one waypoint")

        # Validate all waypoints have timestamps
        for i, wp in enumerate(self.waypoints):
            if wp.timestamp is None:
                raise ValueError(f"Waypoint {i} must have a timestamp for Flight")

        # Validate timestamps are monotonically increasing
        for i in range(1, len(self.waypoints)):
            if self.waypoints[i].timestamp <= self.waypoints[i-1].timestamp:
                raise ValueError(
                    f"Waypoint timestamps must be monotonically increasing. "
                    f"Waypoint {i} timestamp ({self.waypoints[i].timestamp}) <= "
                    f"Waypoint {i-1} timestamp ({self.waypoints[i-1].timestamp})"
                )

    @property
    def start_time(self) -> float:
        """Flight start time (timestamp of first waypoint)."""
        return self.waypoints[0].timestamp

    @property
    def end_time(self) -> float:
        """Flight end time (timestamp of last waypoint)."""
        return self.waypoints[-1].timestamp

    @property
    def duration(self) -> float:
        """Total flight duration in seconds."""
        return self.end_time - self.start_time

    def to_dict(self) -> Dict[str, Any]:
        """Convert to JSON-serializable dictionary."""
        return {
            "drone_id": self.drone_id,
            "waypoints": [wp.to_dict() for wp in self.waypoints]
        }

    @classmethod
    def from_dict(cls, data: Dict[str, Any]) -> Flight:
        """Create Flight from dictionary."""
        return cls(
            drone_id=data["drone_id"],
            waypoints=tuple(Waypoint.from_dict(wp) for wp in data["waypoints"])
        )

    @classmethod
    def from_waypoint_list(
        cls,
        drone_id: str,
        waypoints: List[Waypoint]
    ) -> Flight:
        """Create Flight from a list of waypoints (convenience constructor)."""
        return cls(drone_id=drone_id, waypoints=tuple(waypoints))


@dataclass(frozen=True)
class ConflictInfo:
    """
    Detailed information about a detected conflict between drones.

    Attributes:
        conflicting_drone_id: ID of the drone causing the conflict
        conflict_location: (x, y, z) location where conflict was detected
        conflict_time_start: Start of the conflict time window
        conflict_time_end: End of the conflict time window
        min_separation_distance: Minimum observed distance during conflict
        primary_position: Position of primary drone at minimum separation
        other_position: Position of other drone at minimum separation
    """
    conflicting_drone_id: str
    conflict_location: Tuple[float, float, float]
    conflict_time_start: float
    conflict_time_end: float
    min_separation_distance: float
    primary_position: Tuple[float, float, float]
    other_position: Tuple[float, float, float]

    @property
    def conflict_duration(self) -> float:
        """Duration of the conflict in seconds."""
        return self.conflict_time_end - self.conflict_time_start

    @property
    def conflict_time_window(self) -> Tuple[float, float]:
        """Conflict time window as (start, end) tuple."""
        return (self.conflict_time_start, self.conflict_time_end)

    def to_dict(self) -> Dict[str, Any]:
        """Convert to JSON-serializable dictionary."""
        return {
            "conflicting_drone_id": self.conflicting_drone_id,
            "conflict_location": list(self.conflict_location),
            "conflict_time_start": self.conflict_time_start,
            "conflict_time_end": self.conflict_time_end,
            "conflict_time_window": [self.conflict_time_start, self.conflict_time_end],
            "min_separation_distance": round(self.min_separation_distance, 4),
            "primary_position": list(self.primary_position),
            "other_position": list(self.other_position)
        }

    @classmethod
    def from_dict(cls, data: Dict[str, Any]) -> ConflictInfo:
        """Create ConflictInfo from dictionary."""
        return cls(
            conflicting_drone_id=data["conflicting_drone_id"],
            conflict_location=tuple(data["conflict_location"]),
            conflict_time_start=float(data["conflict_time_start"]),
            conflict_time_end=float(data["conflict_time_end"]),
            min_separation_distance=float(data["min_separation_distance"]),
            primary_position=tuple(data["primary_position"]),
            other_position=tuple(data["other_position"])
        )


@dataclass
class PerformanceMetrics:
    """
    Performance metrics from conflict detection.

    Tracks execution time, pruning efficiency, and optimization statistics
    for benchmarking and performance analysis.
    """
    execution_time_ms: float = 0.0
    segments_checked: int = 0
    segments_pruned: int = 0
    time_samples_checked: int = 0
    cpa_calculations: int = 0
    early_terminations: int = 0

    @property
    def pruning_efficiency(self) -> float:
        """Percentage of segments pruned via CPA optimization (0-100)."""
        total = self.segments_checked + self.segments_pruned
        if total == 0:
            return 0.0
        return (self.segments_pruned / total) * 100.0

    @property
    def speedup_factor(self) -> float:
        """Estimated speedup from pruning (1.0 = no speedup)."""
        if self.segments_checked == 0:
            return 1.0
        total = self.segments_checked + self.segments_pruned
        return total / self.segments_checked if self.segments_checked > 0 else 1.0

    def to_dict(self) -> Dict[str, Any]:
        """Convert to JSON-serializable dictionary."""
        return {
            "execution_time_ms": round(self.execution_time_ms, 3),
            "segments_checked": self.segments_checked,
            "segments_pruned": self.segments_pruned,
            "time_samples_checked": self.time_samples_checked,
            "cpa_calculations": self.cpa_calculations,
            "early_terminations": self.early_terminations,
            "pruning_efficiency_percent": round(self.pruning_efficiency, 2),
            "speedup_factor": round(self.speedup_factor, 2)
        }


@dataclass
class DeconflictionResult:
    """
    Result of a deconfliction check for a primary mission.

    Attributes:
        status: CLEAR if no conflicts, CONFLICT if conflicts detected
        conflicts: List of conflict details (empty if CLEAR)
        checked_flights: Number of flights checked against
        safety_buffer: Safety buffer distance used in meters
        primary_drone_id: ID of the primary drone checked
        performance: Performance metrics from detection algorithm
    """
    status: DeconflictionStatus
    conflicts: List[ConflictInfo] = field(default_factory=list)
    checked_flights: int = 0
    safety_buffer: float = 10.0
    primary_drone_id: str = ""
    performance: PerformanceMetrics = field(default_factory=PerformanceMetrics)

    @property
    def is_clear(self) -> bool:
        """Returns True if no conflicts were detected."""
        return self.status == DeconflictionStatus.CLEAR

    @property
    def has_conflicts(self) -> bool:
        """Returns True if conflicts were detected."""
        return self.status == DeconflictionStatus.CONFLICT

    @property
    def conflict_count(self) -> int:
        """Number of distinct conflicts detected."""
        return len(self.conflicts)

    @property
    def conflicting_drone_ids(self) -> List[str]:
        """List of unique drone IDs that caused conflicts."""
        return list(set(c.conflicting_drone_id for c in self.conflicts))

    def to_dict(self) -> Dict[str, Any]:
        """Convert to JSON-serializable dictionary."""
        return {
            "status": self.status.value,
            "conflicts": [c.to_dict() for c in self.conflicts],
            "checked_flights": self.checked_flights,
            "safety_buffer": self.safety_buffer,
            "primary_drone_id": self.primary_drone_id,
            "conflict_count": self.conflict_count,
            "conflicting_drone_ids": self.conflicting_drone_ids,
            "performance": self.performance.to_dict()
        }

    @classmethod
    def from_dict(cls, data: Dict[str, Any]) -> DeconflictionResult:
        """Create DeconflictionResult from dictionary."""
        return cls(
            status=DeconflictionStatus(data["status"]),
            conflicts=[ConflictInfo.from_dict(c) for c in data.get("conflicts", [])],
            checked_flights=int(data.get("checked_flights", 0)),
            safety_buffer=float(data.get("safety_buffer", 10.0)),
            primary_drone_id=data.get("primary_drone_id", "")
        )

    @classmethod
    def clear(
        cls,
        checked_flights: int,
        safety_buffer: float,
        primary_drone_id: str,
        performance: Optional[PerformanceMetrics] = None
    ) -> DeconflictionResult:
        """Factory method to create a CLEAR result."""
        return cls(
            status=DeconflictionStatus.CLEAR,
            conflicts=[],
            checked_flights=checked_flights,
            safety_buffer=safety_buffer,
            primary_drone_id=primary_drone_id,
            performance=performance or PerformanceMetrics()
        )

    @classmethod
    def conflict(
        cls,
        conflicts: List[ConflictInfo],
        checked_flights: int,
        safety_buffer: float,
        primary_drone_id: str,
        performance: Optional[PerformanceMetrics] = None
    ) -> DeconflictionResult:
        """Factory method to create a CONFLICT result."""
        return cls(
            status=DeconflictionStatus.CONFLICT,
            conflicts=conflicts,
            checked_flights=checked_flights,
            safety_buffer=safety_buffer,
            primary_drone_id=primary_drone_id,
            performance=performance or PerformanceMetrics()
        )


@dataclass(frozen=True)
class TimeWindow:
    """
    Represents a time window with start and end times.

    Utility class for temporal calculations.
    """
    start: float
    end: float

    def __post_init__(self):
        if self.end < self.start:
            raise ValueError("TimeWindow end must be >= start")

    @property
    def duration(self) -> float:
        """Duration of the time window in seconds."""
        return self.end - self.start

    def overlaps(self, other: TimeWindow) -> bool:
        """Check if this time window overlaps with another."""
        return self.start < other.end and other.start < self.end

    def intersection(self, other: TimeWindow) -> Optional[TimeWindow]:
        """
        Calculate the intersection of two time windows.

        Returns None if no overlap exists.
        """
        if not self.overlaps(other):
            return None
        return TimeWindow(
            start=max(self.start, other.start),
            end=min(self.end, other.end)
        )

    def contains(self, time: float) -> bool:
        """Check if a time point is within this window."""
        return self.start <= time <= self.end

    def to_tuple(self) -> Tuple[float, float]:
        """Return as (start, end) tuple."""
        return (self.start, self.end)
