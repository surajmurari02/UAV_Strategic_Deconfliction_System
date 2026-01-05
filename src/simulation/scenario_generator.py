"""
Scenario Generator for UAV Deconfliction Testing.

This module generates various test scenarios demonstrating different
conflict and non-conflict situations.

Each scenario includes:
- A primary drone mission
- One or more simulated flights
- Expected outcome (CLEAR or CONFLICT)
- Description of the scenario

All scenarios use deterministic values for reproducibility.
"""

from __future__ import annotations

from typing import List, Tuple, NamedTuple
from dataclasses import dataclass
import math

from ..core.models import Waypoint, Mission, Flight


@dataclass
class Scenario:
    """
    A complete test scenario for deconfliction.

    Attributes:
        name: Human-readable scenario name
        description: Detailed description of what the scenario tests
        primary_mission: The primary drone's mission
        other_flights: List of other drone flights in the airspace
        expected_clear: True if mission should be CLEAR, False if CONFLICT expected
        safety_buffer: Recommended safety buffer for this scenario
    """
    name: str
    description: str
    primary_mission: Mission
    other_flights: List[Flight]
    expected_clear: bool
    safety_buffer: float = 10.0


class ScenarioGenerator:
    """
    Generates test scenarios for deconfliction system validation.

    Provides various scenarios covering:
    - Clear missions (no conflicts)
    - Head-on collisions
    - Crossing paths
    - Near misses (boundary cases)
    - Altitude separation (3D)
    - Temporal separation
    - Multiple conflicts
    """

    def __init__(self, safety_buffer: float = 10.0):
        """
        Initialize the scenario generator.

        Args:
            safety_buffer: Default safety buffer for generated scenarios
        """
        self.safety_buffer = safety_buffer

    def generate_clear_mission(self) -> Scenario:
        """
        Generate a scenario with no conflicts - well-separated flights.

        The primary drone flies along the X-axis while other drones
        fly in distant areas.
        """
        # Primary mission: fly along x-axis at ground level
        primary_waypoints = [
            Waypoint(x=0.0, y=0.0, z=50.0),
            Waypoint(x=100.0, y=0.0, z=50.0),
            Waypoint(x=200.0, y=0.0, z=50.0),
        ]
        primary = Mission.from_waypoint_list(
            drone_id="primary",
            waypoints=primary_waypoints,
            start_time=0.0,
            end_time=60.0
        )

        # Other flight: far away in Y direction
        other_waypoints = [
            Waypoint(x=0.0, y=500.0, z=50.0, timestamp=0.0),
            Waypoint(x=100.0, y=500.0, z=50.0, timestamp=30.0),
            Waypoint(x=200.0, y=500.0, z=50.0, timestamp=60.0),
        ]
        other = Flight.from_waypoint_list(
            drone_id="other_1",
            waypoints=other_waypoints
        )

        return Scenario(
            name="Clear Mission",
            description="Primary drone flies along X-axis while other drone "
                       "operates 500m away in Y direction. No spatial overlap.",
            primary_mission=primary,
            other_flights=[other],
            expected_clear=True,
            safety_buffer=self.safety_buffer
        )

    def generate_head_on_collision(self) -> Scenario:
        """
        Generate a head-on collision scenario.

        Two drones fly directly towards each other on the same path.
        """
        # Primary: west to east
        primary_waypoints = [
            Waypoint(x=0.0, y=100.0, z=50.0),
            Waypoint(x=200.0, y=100.0, z=50.0),
        ]
        primary = Mission.from_waypoint_list(
            drone_id="primary",
            waypoints=primary_waypoints,
            start_time=0.0,
            end_time=40.0
        )

        # Other: east to west - direct collision course
        other_waypoints = [
            Waypoint(x=200.0, y=100.0, z=50.0, timestamp=0.0),
            Waypoint(x=0.0, y=100.0, z=50.0, timestamp=40.0),
        ]
        other = Flight.from_waypoint_list(
            drone_id="other_headon",
            waypoints=other_waypoints
        )

        return Scenario(
            name="Head-On Collision",
            description="Two drones fly directly towards each other "
                       "on the same path. Maximum conflict scenario.",
            primary_mission=primary,
            other_flights=[other],
            expected_clear=False,
            safety_buffer=self.safety_buffer
        )

    def generate_crossing_paths(self) -> Scenario:
        """
        Generate a crossing paths scenario (X-pattern).

        Two drones cross paths at approximately the same time.
        """
        # Primary: southwest to northeast diagonal
        primary_waypoints = [
            Waypoint(x=0.0, y=0.0, z=50.0),
            Waypoint(x=200.0, y=200.0, z=50.0),
        ]
        primary = Mission.from_waypoint_list(
            drone_id="primary",
            waypoints=primary_waypoints,
            start_time=0.0,
            end_time=40.0
        )

        # Other: northwest to southeast diagonal
        other_waypoints = [
            Waypoint(x=0.0, y=200.0, z=50.0, timestamp=0.0),
            Waypoint(x=200.0, y=0.0, z=50.0, timestamp=40.0),
        ]
        other = Flight.from_waypoint_list(
            drone_id="other_crossing",
            waypoints=other_waypoints
        )

        return Scenario(
            name="Crossing Paths",
            description="Two drones fly diagonal paths that cross "
                       "at the center point at the same time (X-pattern).",
            primary_mission=primary,
            other_flights=[other],
            expected_clear=False,
            safety_buffer=self.safety_buffer
        )

    def generate_near_miss(self) -> Scenario:
        """
        Generate a near-miss scenario - just within safety buffer.

        Drones pass close but within the safety buffer threshold.
        """
        # Primary: fly along x=100
        primary_waypoints = [
            Waypoint(x=100.0, y=0.0, z=50.0),
            Waypoint(x=100.0, y=200.0, z=50.0),
        ]
        primary = Mission.from_waypoint_list(
            drone_id="primary",
            waypoints=primary_waypoints,
            start_time=0.0,
            end_time=40.0
        )

        # Other: fly along x=105 (5m apart, within 10m buffer)
        other_waypoints = [
            Waypoint(x=105.0, y=200.0, z=50.0, timestamp=0.0),
            Waypoint(x=105.0, y=0.0, z=50.0, timestamp=40.0),
        ]
        other = Flight.from_waypoint_list(
            drone_id="other_nearmiss",
            waypoints=other_waypoints
        )

        return Scenario(
            name="Near Miss",
            description="Two drones fly parallel paths 5m apart "
                       "(within 10m safety buffer). Demonstrates "
                       "boundary detection.",
            primary_mission=primary,
            other_flights=[other],
            expected_clear=False,
            safety_buffer=self.safety_buffer
        )

    def generate_altitude_separation(self) -> Scenario:
        """
        Generate altitude separation scenario (3D clear).

        Same XY path but different altitudes beyond safety buffer.
        """
        # Primary: fly at 50m altitude
        primary_waypoints = [
            Waypoint(x=0.0, y=100.0, z=50.0),
            Waypoint(x=200.0, y=100.0, z=50.0),
        ]
        primary = Mission.from_waypoint_list(
            drone_id="primary",
            waypoints=primary_waypoints,
            start_time=0.0,
            end_time=40.0
        )

        # Other: same XY path but at 80m altitude (30m vertical separation)
        other_waypoints = [
            Waypoint(x=0.0, y=100.0, z=80.0, timestamp=0.0),
            Waypoint(x=200.0, y=100.0, z=80.0, timestamp=40.0),
        ]
        other = Flight.from_waypoint_list(
            drone_id="other_altitude",
            waypoints=other_waypoints
        )

        return Scenario(
            name="Altitude Separation",
            description="Two drones fly identical XY paths but "
                       "separated by 30m vertically. Clear in 3D despite "
                       "2D overlap.",
            primary_mission=primary,
            other_flights=[other],
            expected_clear=True,
            safety_buffer=self.safety_buffer
        )

    def generate_temporal_separation(self) -> Scenario:
        """
        Generate temporal separation scenario.

        Same path but different times - no overlap.
        """
        # Primary: 0-40 seconds
        primary_waypoints = [
            Waypoint(x=0.0, y=100.0, z=50.0),
            Waypoint(x=200.0, y=100.0, z=50.0),
        ]
        primary = Mission.from_waypoint_list(
            drone_id="primary",
            waypoints=primary_waypoints,
            start_time=0.0,
            end_time=40.0
        )

        # Other: same path but 60-100 seconds (20s gap)
        other_waypoints = [
            Waypoint(x=0.0, y=100.0, z=50.0, timestamp=60.0),
            Waypoint(x=200.0, y=100.0, z=50.0, timestamp=100.0),
        ]
        other = Flight.from_waypoint_list(
            drone_id="other_temporal",
            waypoints=other_waypoints
        )

        return Scenario(
            name="Temporal Separation",
            description="Two drones fly identical paths but at "
                       "different times (20s gap). No temporal overlap.",
            primary_mission=primary,
            other_flights=[other],
            expected_clear=True,
            safety_buffer=self.safety_buffer
        )

    def generate_multiple_conflicts(self) -> Scenario:
        """
        Generate a scenario with multiple conflicting drones.

        Primary drone encounters conflicts with three different drones.
        """
        # Primary: long mission across the area
        primary_waypoints = [
            Waypoint(x=0.0, y=100.0, z=50.0),
            Waypoint(x=100.0, y=100.0, z=50.0),
            Waypoint(x=200.0, y=100.0, z=50.0),
            Waypoint(x=300.0, y=100.0, z=50.0),
        ]
        primary = Mission.from_waypoint_list(
            drone_id="primary",
            waypoints=primary_waypoints,
            start_time=0.0,
            end_time=90.0
        )

        # Conflict 1: crosses at x=50
        conflict1_waypoints = [
            Waypoint(x=50.0, y=0.0, z=50.0, timestamp=10.0),
            Waypoint(x=50.0, y=200.0, z=50.0, timestamp=25.0),
        ]
        conflict1 = Flight.from_waypoint_list(
            drone_id="conflict_drone_1",
            waypoints=conflict1_waypoints
        )

        # Conflict 2: crosses at x=150
        conflict2_waypoints = [
            Waypoint(x=150.0, y=200.0, z=50.0, timestamp=40.0),
            Waypoint(x=150.0, y=0.0, z=50.0, timestamp=55.0),
        ]
        conflict2 = Flight.from_waypoint_list(
            drone_id="conflict_drone_2",
            waypoints=conflict2_waypoints
        )

        # Conflict 3: crosses at x=250
        conflict3_waypoints = [
            Waypoint(x=250.0, y=0.0, z=50.0, timestamp=70.0),
            Waypoint(x=250.0, y=200.0, z=50.0, timestamp=85.0),
        ]
        conflict3 = Flight.from_waypoint_list(
            drone_id="conflict_drone_3",
            waypoints=conflict3_waypoints
        )

        return Scenario(
            name="Multiple Conflicts",
            description="Primary drone encounters three separate "
                       "conflicts at different points along its route.",
            primary_mission=primary,
            other_flights=[conflict1, conflict2, conflict3],
            expected_clear=False,
            safety_buffer=self.safety_buffer
        )

    def generate_complex_3d_scenario(self) -> Scenario:
        """
        Generate a complex 3D scenario with altitude changes.

        Demonstrates full 4D (3D + time) conflict detection.
        """
        # Primary: climb, cruise, descend pattern
        primary_waypoints = [
            Waypoint(x=0.0, y=0.0, z=10.0),      # takeoff
            Waypoint(x=50.0, y=50.0, z=100.0),   # climb
            Waypoint(x=150.0, y=50.0, z=100.0),  # cruise
            Waypoint(x=200.0, y=100.0, z=50.0),  # descend
            Waypoint(x=200.0, y=100.0, z=10.0),  # land
        ]
        primary = Mission.from_waypoint_list(
            drone_id="primary",
            waypoints=primary_waypoints,
            start_time=0.0,
            end_time=120.0
        )

        # Other drone: intersects during cruise phase
        other_waypoints = [
            Waypoint(x=100.0, y=0.0, z=100.0, timestamp=40.0),
            Waypoint(x=100.0, y=100.0, z=100.0, timestamp=80.0),
        ]
        other = Flight.from_waypoint_list(
            drone_id="other_3d",
            waypoints=other_waypoints
        )

        return Scenario(
            name="Complex 3D Maneuver",
            description="Primary drone performs climb-cruise-descend "
                       "pattern while another drone crosses at cruise altitude.",
            primary_mission=primary,
            other_flights=[other],
            expected_clear=False,
            safety_buffer=self.safety_buffer
        )

    def generate_hovering_drone(self) -> Scenario:
        """
        Generate a scenario with a hovering (stationary) drone.

        Tests single-waypoint trajectory handling.
        """
        # Primary: fly through area
        primary_waypoints = [
            Waypoint(x=0.0, y=100.0, z=50.0),
            Waypoint(x=200.0, y=100.0, z=50.0),
        ]
        primary = Mission.from_waypoint_list(
            drone_id="primary",
            waypoints=primary_waypoints,
            start_time=0.0,
            end_time=40.0
        )

        # Other: hovering at a point on primary's path
        # Single waypoint but with start/end timestamps
        hover_wp = Waypoint(x=100.0, y=100.0, z=50.0, timestamp=0.0)
        hover_wp_end = Waypoint(x=100.0, y=100.0, z=50.0, timestamp=60.0)
        hover = Flight.from_waypoint_list(
            drone_id="hovering_drone",
            waypoints=[hover_wp, hover_wp_end]
        )

        return Scenario(
            name="Hovering Obstacle",
            description="Primary drone's path passes through a "
                       "location where another drone is hovering.",
            primary_mission=primary,
            other_flights=[hover],
            expected_clear=False,
            safety_buffer=self.safety_buffer
        )

    def generate_safe_parallel_paths(self) -> Scenario:
        """
        Generate parallel paths just outside safety buffer.

        Boundary case: 15m apart with 10m buffer = CLEAR.
        """
        # Primary: fly along y=100
        primary_waypoints = [
            Waypoint(x=0.0, y=100.0, z=50.0),
            Waypoint(x=200.0, y=100.0, z=50.0),
        ]
        primary = Mission.from_waypoint_list(
            drone_id="primary",
            waypoints=primary_waypoints,
            start_time=0.0,
            end_time=40.0
        )

        # Other: fly along y=115 (15m apart, outside 10m buffer)
        other_waypoints = [
            Waypoint(x=0.0, y=115.0, z=50.0, timestamp=0.0),
            Waypoint(x=200.0, y=115.0, z=50.0, timestamp=40.0),
        ]
        other = Flight.from_waypoint_list(
            drone_id="other_parallel",
            waypoints=other_waypoints
        )

        return Scenario(
            name="Safe Parallel Paths",
            description="Two drones fly parallel paths 15m apart "
                       "(outside 10m safety buffer). Boundary clear case.",
            primary_mission=primary,
            other_flights=[other],
            expected_clear=True,
            safety_buffer=self.safety_buffer
        )

    def get_all_scenarios(self) -> List[Scenario]:
        """
        Generate all available test scenarios.

        Returns:
            List of all Scenario objects
        """
        return [
            self.generate_clear_mission(),
            self.generate_head_on_collision(),
            self.generate_crossing_paths(),
            self.generate_near_miss(),
            self.generate_altitude_separation(),
            self.generate_temporal_separation(),
            self.generate_multiple_conflicts(),
            self.generate_complex_3d_scenario(),
            self.generate_hovering_drone(),
            self.generate_safe_parallel_paths(),
        ]

    def get_demo_scenarios(self) -> List[Scenario]:
        """
        Get a curated set of scenarios for demonstration.

        Returns:
            List of key demonstration scenarios
        """
        return [
            self.generate_clear_mission(),
            self.generate_head_on_collision(),
            self.generate_crossing_paths(),
            self.generate_altitude_separation(),
            self.generate_multiple_conflicts(),
            self.generate_near_miss(),
        ]


def generate_random_flight(
    drone_id: str,
    num_waypoints: int = 4,
    area_size: float = 500.0,
    altitude_range: Tuple[float, float] = (30.0, 100.0),
    start_time: float = 0.0,
    duration: float = 60.0,
    seed: int = 42
) -> Flight:
    """
    Generate a random flight path for testing.

    Uses a deterministic seed for reproducibility.

    Args:
        drone_id: Identifier for the drone
        num_waypoints: Number of waypoints in the path
        area_size: Size of the operational area (square)
        altitude_range: (min, max) altitude in meters
        start_time: Flight start time
        duration: Total flight duration
        seed: Random seed for reproducibility

    Returns:
        Flight object with random but deterministic path
    """
    import random
    random.seed(seed)

    waypoints = []
    time_per_segment = duration / max(1, num_waypoints - 1)

    for i in range(num_waypoints):
        x = random.uniform(0, area_size)
        y = random.uniform(0, area_size)
        z = random.uniform(altitude_range[0], altitude_range[1])
        t = start_time + i * time_per_segment

        waypoints.append(Waypoint(x=x, y=y, z=z, timestamp=t))

    return Flight.from_waypoint_list(drone_id=drone_id, waypoints=waypoints)


def generate_circular_pattern_flight(
    drone_id: str,
    center: Tuple[float, float] = (100.0, 100.0),
    radius: float = 50.0,
    altitude: float = 50.0,
    num_points: int = 8,
    start_time: float = 0.0,
    duration: float = 60.0
) -> Flight:
    """
    Generate a flight that follows a circular pattern.

    Args:
        drone_id: Identifier for the drone
        center: Center point of the circle (x, y)
        radius: Radius of the circle
        altitude: Flight altitude
        num_points: Number of waypoints on the circle
        start_time: Flight start time
        duration: Total flight duration

    Returns:
        Flight following circular path
    """
    waypoints = []
    time_per_point = duration / num_points

    for i in range(num_points + 1):  # +1 to close the loop
        angle = 2 * math.pi * i / num_points
        x = center[0] + radius * math.cos(angle)
        y = center[1] + radius * math.sin(angle)
        t = start_time + i * time_per_point

        waypoints.append(Waypoint(x=x, y=y, z=altitude, timestamp=t))

    return Flight.from_waypoint_list(drone_id=drone_id, waypoints=waypoints)
