"""
Tests for Spatial Check module.

Tests 3D distance calculations, bounding boxes, and spatial analysis.
"""

import pytest
import numpy as np
from src.core.models import Waypoint, Mission, Flight
from src.core.trajectory import Trajectory
from src.core.spatial_check import (
    SpatialChecker,
    BoundingBox3D,
    check_spatial_conflict,
    calculate_min_separation,
)


# ==================== Fixtures ====================

@pytest.fixture
def checker():
    return SpatialChecker(safety_buffer=10.0)


@pytest.fixture
def simple_primary():
    mission = Mission.from_waypoint_list(
        drone_id="primary",
        waypoints=[
            Waypoint(x=0.0, y=0.0, z=50.0),
            Waypoint(x=100.0, y=0.0, z=50.0),
        ],
        start_time=0.0,
        end_time=40.0
    )
    return Trajectory.from_mission(mission)


@pytest.fixture
def nearby_trajectory():
    flight = Flight.from_waypoint_list(
        drone_id="nearby",
        waypoints=[
            Waypoint(x=0.0, y=5.0, z=50.0, timestamp=0.0),
            Waypoint(x=100.0, y=5.0, z=50.0, timestamp=40.0),
        ]
    )
    return Trajectory.from_flight(flight)


@pytest.fixture
def distant_trajectory():
    flight = Flight.from_waypoint_list(
        drone_id="distant",
        waypoints=[
            Waypoint(x=500.0, y=500.0, z=50.0, timestamp=0.0),
            Waypoint(x=600.0, y=600.0, z=50.0, timestamp=40.0),
        ]
    )
    return Trajectory.from_flight(flight)


@pytest.fixture
def high_altitude_trajectory():
    flight = Flight.from_waypoint_list(
        drone_id="high",
        waypoints=[
            Waypoint(x=0.0, y=0.0, z=100.0, timestamp=0.0),
            Waypoint(x=100.0, y=0.0, z=100.0, timestamp=40.0),
        ]
    )
    return Trajectory.from_flight(flight)


# ==================== BoundingBox3D Tests ====================

class TestBoundingBox3D:
    """Tests for 3D bounding box."""

    def test_from_trajectory(self, simple_primary):
        bbox = BoundingBox3D.from_trajectory(simple_primary)

        assert bbox.x_min >= 0.0 and bbox.x_max <= 100.0
        assert bbox.z_min == 50.0 and bbox.z_max == 50.0

    def test_expand(self):
        bbox = BoundingBox3D(x_min=0.0, x_max=10.0, y_min=0.0, y_max=10.0, z_min=0.0, z_max=10.0)
        expanded = bbox.expand(5.0)

        assert expanded.x_min == -5.0 and expanded.x_max == 15.0

    def test_intersects_overlapping(self):
        bbox1 = BoundingBox3D(x_min=0.0, x_max=10.0, y_min=0.0, y_max=10.0, z_min=0.0, z_max=10.0)
        bbox2 = BoundingBox3D(x_min=5.0, x_max=15.0, y_min=5.0, y_max=15.0, z_min=5.0, z_max=15.0)

        assert bbox1.intersects(bbox2)
        assert bbox2.intersects(bbox1)

    def test_intersects_disjoint(self):
        bbox1 = BoundingBox3D(x_min=0.0, x_max=10.0, y_min=0.0, y_max=10.0, z_min=0.0, z_max=10.0)
        bbox2 = BoundingBox3D(x_min=20.0, x_max=30.0, y_min=20.0, y_max=30.0, z_min=20.0, z_max=30.0)

        assert not bbox1.intersects(bbox2)


# ==================== Distance Calculation Tests ====================

class TestDistanceCalculations:
    """Tests for distance calculations."""

    def test_distance_3d(self, checker):
        p1 = np.array([0.0, 0.0, 0.0])
        p2 = np.array([3.0, 4.0, 0.0])

        dist = checker.distance_3d(p1, p2)
        assert abs(dist - 5.0) < 0.01

    def test_distance_3d_with_altitude(self, checker):
        p1 = np.array([0.0, 0.0, 0.0])
        p2 = np.array([0.0, 0.0, 10.0])

        dist = checker.distance_3d(p1, p2)
        assert abs(dist - 10.0) < 0.01


# ==================== Buffer Check Tests ====================

class TestBufferChecks:
    """Tests for safety buffer checking."""

    def test_within_buffer(self, checker):
        p1 = np.array([0.0, 0.0, 50.0])
        p2 = np.array([5.0, 0.0, 50.0])  # 5m away, buffer is 10m

        assert checker.is_within_buffer(p1, p2)

    def test_outside_buffer(self, checker):
        p1 = np.array([0.0, 0.0, 50.0])
        p2 = np.array([20.0, 0.0, 50.0])  # 20m away, buffer is 10m

        assert not checker.is_within_buffer(p1, p2)

    def test_exactly_at_buffer(self):
        checker = SpatialChecker(safety_buffer=10.0)
        p1 = np.array([0.0, 0.0, 50.0])
        p2 = np.array([10.0, 0.0, 50.0])  # Exactly 10m away

        # At boundary should not be within buffer (< not <=)
        assert not checker.is_within_buffer(p1, p2)


# ==================== Bounding Box Intersection Tests ====================

class TestBoundingBoxIntersection:
    """Tests for bounding box intersection."""

    def test_intersecting_trajectories(self, checker, simple_primary, nearby_trajectory):
        assert checker.bounding_boxes_intersect(simple_primary, nearby_trajectory)

    def test_non_intersecting_trajectories(self, checker, simple_primary, distant_trajectory):
        assert not checker.bounding_boxes_intersect(simple_primary, distant_trajectory)


# ==================== Altitude Separation Tests ====================

class TestAltitudeSeparation:
    """Tests for altitude separation checking."""

    def test_sufficient_altitude_separation(self, checker, simple_primary, high_altitude_trajectory):
        # 50m separation is > 10m buffer
        assert checker.check_altitude_separation(simple_primary, high_altitude_trajectory)

    def test_insufficient_altitude_separation(self, checker, simple_primary, nearby_trajectory):
        # Same altitude
        assert not checker.check_altitude_separation(simple_primary, nearby_trajectory)

    def test_custom_separation_requirement(self, simple_primary, high_altitude_trajectory):
        checker = SpatialChecker(safety_buffer=10.0)

        # Require 100m separation (50m actual) - not sufficient
        assert not checker.check_altitude_separation(
            simple_primary, high_altitude_trajectory, required=100.0
        )


# ==================== Proximity Analysis Tests ====================

class TestProximityAnalysis:
    """Tests for proximity analysis."""

    def test_analyze_proximity(self, checker, simple_primary, nearby_trajectory):
        min_dist, time_at_min, within_buffer = checker.analyze_proximity(
            simple_primary, nearby_trajectory, 0.0, 40.0, resolution=1.0
        )

        assert min_dist > 0
        assert within_buffer  # 5m < 10m buffer

    def test_proximity_distant_trajectories(self, checker, simple_primary, distant_trajectory):
        min_dist, time_at_min, within_buffer = checker.analyze_proximity(
            simple_primary, distant_trajectory, 0.0, 40.0, resolution=1.0
        )

        assert not within_buffer
        assert min_dist > 100  # Very far apart


# ==================== Conflict Point Detection Tests ====================

class TestConflictPointDetection:
    """Tests for finding conflict points."""

    def test_find_conflict_points(self, checker, simple_primary, nearby_trajectory):
        points = checker.find_conflict_points(
            simple_primary, nearby_trajectory, 0.0, 40.0, resolution=1.0
        )

        assert len(points) > 0
        for t, pos_p, pos_o, dist in points:
            assert dist < 10.0  # All points are conflicts

    def test_no_conflict_points(self, checker, simple_primary, distant_trajectory):
        points = checker.find_conflict_points(
            simple_primary, distant_trajectory, 0.0, 40.0, resolution=1.0
        )

        assert len(points) == 0


# ==================== Filter Candidates Tests ====================

class TestFilterCandidates:
    """Tests for filter_candidates method."""

    def test_filter_removes_distant(self, checker, simple_primary, nearby_trajectory, distant_trajectory):
        candidates = checker.filter_candidates(
            simple_primary, [nearby_trajectory, distant_trajectory]
        )

        drone_ids = [c.drone_id for c in candidates]
        assert "nearby" in drone_ids
        assert "distant" not in drone_ids

    def test_filter_removes_altitude_separated(self, checker, simple_primary, high_altitude_trajectory):
        candidates = checker.filter_candidates(simple_primary, [high_altitude_trajectory])

        assert len(candidates) == 0


# ==================== Convenience Function Tests ====================

class TestConvenienceFunctions:
    """Tests for convenience functions."""

    def test_check_spatial_conflict_true(self):
        assert check_spatial_conflict((0, 0, 0), (5, 0, 0), safety_buffer=10.0)

    def test_check_spatial_conflict_false(self):
        assert not check_spatial_conflict((0, 0, 0), (20, 0, 0), safety_buffer=10.0)

    def test_calculate_min_separation(self, simple_primary, nearby_trajectory):
        min_dist, time_of_min = calculate_min_separation(
            simple_primary, nearby_trajectory, 0.0, 40.0
        )

        assert min_dist > 0
        assert 0.0 <= time_of_min <= 40.0
