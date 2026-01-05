"""
Deconfliction Service - Main API for UAV Strategic Deconfliction.

This module provides the primary interface for checking drone missions
against other flights in shared airspace.

Usage:
    service = DeconflictionService(safety_buffer=10.0)
    result = service.check_mission(primary_mission, other_flights)

    if result.has_conflicts:
        print(f"Conflicts detected: {result.conflict_count}")
        for conflict in result.conflicts:
            print(f"  - {conflict.conflicting_drone_id} at {conflict.conflict_time_start}")
"""

from __future__ import annotations

from typing import List, Dict, Any, Optional
import json
from dataclasses import dataclass

from ..core.models import (
    Mission,
    Flight,
    ConflictInfo,
    DeconflictionResult,
    DeconflictionStatus,
    PerformanceMetrics
)
from ..core.trajectory import Trajectory
from ..core.conflict_detection import ConflictDetector


@dataclass
class ServiceConfig:
    """
    Configuration for the deconfliction service.

    Attributes:
        safety_buffer: Minimum separation distance in meters (default: 10.0)
        time_resolution: Sampling interval in seconds (default: 0.1)
    """
    safety_buffer: float = 10.0
    time_resolution: float = 0.1

    def to_dict(self) -> Dict[str, Any]:
        """Convert to dictionary."""
        return {
            "safety_buffer": self.safety_buffer,
            "time_resolution": self.time_resolution
        }

    @classmethod
    def from_dict(cls, data: Dict[str, Any]) -> ServiceConfig:
        """Create from dictionary."""
        return cls(
            safety_buffer=float(data.get("safety_buffer", 10.0)),
            time_resolution=float(data.get("time_resolution", 0.1))
        )


class DeconflictionService:
    """
    Main service for UAV strategic deconfliction.

    This service acts as the final authority for validating whether a drone's
    planned waypoint mission is safe to execute in shared airspace.

    The service checks for conflicts in both space and time against the
    flight paths of other drones operating in the same airspace.

    Attributes:
        config: Service configuration
        detector: Conflict detector instance
    """

    def __init__(
        self,
        safety_buffer: float = 10.0,
        time_resolution: float = 0.1,
        config: Optional[ServiceConfig] = None
    ):
        """
        Initialize the deconfliction service.

        Args:
            safety_buffer: Minimum separation distance in meters
            time_resolution: Sampling interval in seconds
            config: Optional ServiceConfig (overrides other parameters)
        """
        if config is not None:
            self.config = config
        else:
            self.config = ServiceConfig(
                safety_buffer=safety_buffer,
                time_resolution=time_resolution
            )

        self.detector = ConflictDetector(
            safety_buffer=self.config.safety_buffer,
            time_resolution=self.config.time_resolution
        )

    @property
    def safety_buffer(self) -> float:
        """Current safety buffer distance."""
        return self.config.safety_buffer

    @property
    def time_resolution(self) -> float:
        """Current time resolution for sampling."""
        return self.config.time_resolution

    def check_mission(
        self,
        primary_mission: Mission,
        other_flights: List[Flight]
    ) -> DeconflictionResult:
        """
        Check a primary mission against other flights for conflicts.

        This is the main API method for deconfliction checks.

        Args:
            primary_mission: The mission to validate
            other_flights: List of other flights in the airspace

        Returns:
            DeconflictionResult with status and conflict details
        """
        # Convert mission to trajectory
        primary_trajectory = Trajectory.from_mission(primary_mission)

        # Convert flights to trajectories
        other_trajectories = [
            Trajectory.from_flight(flight) for flight in other_flights
        ]

        # Detect conflicts (now returns tuple with metrics)
        conflicts, metrics = self.detector.detect_conflicts(
            primary_trajectory,
            other_trajectories
        )

        # Build result
        if conflicts:
            return DeconflictionResult.conflict(
                conflicts=conflicts,
                checked_flights=len(other_flights),
                safety_buffer=self.config.safety_buffer,
                primary_drone_id=primary_mission.drone_id,
                performance=metrics
            )
        else:
            return DeconflictionResult.clear(
                checked_flights=len(other_flights),
                safety_buffer=self.config.safety_buffer,
                primary_drone_id=primary_mission.drone_id,
                performance=metrics
            )

    def check_mission_json(
        self,
        primary_mission_dict: Dict[str, Any],
        other_flights_dicts: List[Dict[str, Any]]
    ) -> Dict[str, Any]:
        """
        Check mission using JSON-serializable dictionaries.

        Convenience method for API integration.

        Args:
            primary_mission_dict: Mission as dictionary
            other_flights_dicts: List of flights as dictionaries

        Returns:
            Result as JSON-serializable dictionary
        """
        primary_mission = Mission.from_dict(primary_mission_dict)
        other_flights = [Flight.from_dict(f) for f in other_flights_dicts]

        result = self.check_mission(primary_mission, other_flights)
        return result.to_dict()

    def check_mission_json_string(
        self,
        primary_mission_json: str,
        other_flights_json: str
    ) -> str:
        """
        Check mission using JSON strings.

        Args:
            primary_mission_json: Mission as JSON string
            other_flights_json: List of flights as JSON string

        Returns:
            Result as JSON string
        """
        primary_dict = json.loads(primary_mission_json)
        flights_dicts = json.loads(other_flights_json)

        result_dict = self.check_mission_json(primary_dict, flights_dicts)
        return json.dumps(result_dict, indent=2)

    def check_trajectories(
        self,
        primary: Trajectory,
        others: List[Trajectory],
        primary_drone_id: Optional[str] = None
    ) -> DeconflictionResult:
        """
        Check pre-built trajectories for conflicts.

        Lower-level API for when trajectories are already constructed.

        Args:
            primary: Primary trajectory
            others: List of other trajectories
            primary_drone_id: Optional override for drone ID in result

        Returns:
            DeconflictionResult with status and conflict details
        """
        conflicts, metrics = self.detector.detect_conflicts(primary, others)
        drone_id = primary_drone_id or primary.drone_id

        if conflicts:
            return DeconflictionResult.conflict(
                conflicts=conflicts,
                checked_flights=len(others),
                safety_buffer=self.config.safety_buffer,
                primary_drone_id=drone_id,
                performance=metrics
            )
        else:
            return DeconflictionResult.clear(
                checked_flights=len(others),
                safety_buffer=self.config.safety_buffer,
                primary_drone_id=drone_id,
                performance=metrics
            )

    def get_status_summary(self, result: DeconflictionResult) -> str:
        """
        Generate a human-readable summary of a deconfliction result.

        Args:
            result: The result to summarize

        Returns:
            Summary string
        """
        lines = [
            f"Deconfliction Result for {result.primary_drone_id}",
            f"=" * 50,
            f"Status: {result.status.value}",
            f"Checked against: {result.checked_flights} flight(s)",
            f"Safety buffer: {result.safety_buffer}m",
        ]

        if result.has_conflicts:
            lines.append(f"Conflicts detected: {result.conflict_count}")
            lines.append("")

            for i, conflict in enumerate(result.conflicts, 1):
                lines.append(f"Conflict {i}:")
                lines.append(f"  Drone: {conflict.conflicting_drone_id}")
                lines.append(f"  Time: {conflict.conflict_time_start:.2f}s - {conflict.conflict_time_end:.2f}s")
                lines.append(f"  Duration: {conflict.conflict_duration:.2f}s")
                lines.append(f"  Location: ({conflict.conflict_location[0]:.1f}, "
                           f"{conflict.conflict_location[1]:.1f}, "
                           f"{conflict.conflict_location[2]:.1f})")
                lines.append(f"  Min separation: {conflict.min_separation_distance:.2f}m")
                lines.append("")
        else:
            lines.append("")
            lines.append("No conflicts detected - mission is CLEAR for execution.")

        return "\n".join(lines)

    def validate_mission(self, mission: Mission) -> List[str]:
        """
        Validate a mission for basic correctness.

        Args:
            mission: Mission to validate

        Returns:
            List of validation error messages (empty if valid)
        """
        errors = []

        if len(mission.waypoints) == 0:
            errors.append("Mission must have at least one waypoint")

        if mission.end_time <= mission.start_time:
            errors.append("Mission end_time must be greater than start_time")

        if mission.duration <= 0:
            errors.append("Mission duration must be positive")

        return errors

    def validate_flight(self, flight: Flight) -> List[str]:
        """
        Validate a flight for basic correctness.

        Args:
            flight: Flight to validate

        Returns:
            List of validation error messages (empty if valid)
        """
        errors = []

        if len(flight.waypoints) == 0:
            errors.append("Flight must have at least one waypoint")

        for i, wp in enumerate(flight.waypoints):
            if wp.timestamp is None:
                errors.append(f"Waypoint {i} must have a timestamp")

        # Check timestamp ordering
        for i in range(1, len(flight.waypoints)):
            if (flight.waypoints[i].timestamp is not None and
                flight.waypoints[i-1].timestamp is not None):
                if flight.waypoints[i].timestamp <= flight.waypoints[i-1].timestamp:
                    errors.append(f"Waypoint {i} timestamp must be greater than waypoint {i-1}")

        return errors


def create_service(
    safety_buffer: float = 10.0,
    time_resolution: float = 0.1
) -> DeconflictionService:
    """
    Factory function to create a deconfliction service.

    Args:
        safety_buffer: Minimum separation distance in meters
        time_resolution: Sampling interval in seconds

    Returns:
        Configured DeconflictionService instance
    """
    return DeconflictionService(
        safety_buffer=safety_buffer,
        time_resolution=time_resolution
    )


# Singleton instance for simple use cases
_default_service: Optional[DeconflictionService] = None


def get_default_service() -> DeconflictionService:
    """
    Get the default service instance (creates one if needed).

    Returns:
        Default DeconflictionService instance
    """
    global _default_service
    if _default_service is None:
        _default_service = DeconflictionService()
    return _default_service


def check_mission(
    primary_mission: Mission,
    other_flights: List[Flight],
    safety_buffer: float = 10.0
) -> DeconflictionResult:
    """
    Quick function to check a mission without service instantiation.

    Args:
        primary_mission: Mission to check
        other_flights: Other flights in airspace
        safety_buffer: Minimum separation distance

    Returns:
        DeconflictionResult
    """
    service = DeconflictionService(safety_buffer=safety_buffer)
    return service.check_mission(primary_mission, other_flights)
