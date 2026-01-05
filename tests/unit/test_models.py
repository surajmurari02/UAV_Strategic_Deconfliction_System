"""
Unit tests for core data models.
"""

import pytest
import math

from src.core.models import (
    Waypoint, Mission, Flight, ConflictInfo,
    DeconflictionResult, DeconflictionStatus, TimeWindow
)


class TestWaypoint:
    """Tests for Waypoint class."""

    def test_waypoint_creation_2d(self):
        """Test creating a 2D waypoint (z defaults to 0)."""
        wp = Waypoint(x=100.0, y=200.0)
        assert wp.x == 100.0
        assert wp.y == 200.0
        assert wp.z == 0.0
        assert wp.timestamp is None

    def test_waypoint_creation_3d(self):
        """Test creating a 3D waypoint."""
        wp = Waypoint(x=100.0, y=200.0, z=50.0)
        assert wp.x == 100.0
        assert wp.y == 200.0
        assert wp.z == 50.0

    def test_waypoint_with_timestamp(self):
        """Test waypoint with timestamp."""
        wp = Waypoint(x=0.0, y=0.0, z=0.0, timestamp=10.5)
        assert wp.timestamp == 10.5

    def test_waypoint_to_tuple(self):
        """Test conversion to tuple."""
        wp = Waypoint(x=1.0, y=2.0, z=3.0)
        assert wp.to_tuple() == (1.0, 2.0, 3.0)

    def test_waypoint_to_2d_tuple(self):
        """Test conversion to 2D tuple."""
        wp = Waypoint(x=1.0, y=2.0, z=3.0)
        assert wp.to_2d_tuple() == (1.0, 2.0)

    def test_distance_to_same_point(self):
        """Test distance to same point is zero."""
        wp1 = Waypoint(x=10.0, y=20.0, z=30.0)
        wp2 = Waypoint(x=10.0, y=20.0, z=30.0)
        assert wp1.distance_to(wp2) == 0.0

    def test_distance_to_3d(self):
        """Test 3D distance calculation."""
        wp1 = Waypoint(x=0.0, y=0.0, z=0.0)
        wp2 = Waypoint(x=3.0, y=4.0, z=0.0)
        assert wp1.distance_to(wp2) == 5.0  # 3-4-5 triangle

    def test_distance_to_3d_with_altitude(self):
        """Test 3D distance with altitude difference."""
        wp1 = Waypoint(x=0.0, y=0.0, z=0.0)
        wp2 = Waypoint(x=0.0, y=0.0, z=10.0)
        assert wp1.distance_to(wp2) == 10.0

    def test_distance_2d_ignores_altitude(self):
        """Test 2D distance ignores z coordinate."""
        wp1 = Waypoint(x=0.0, y=0.0, z=0.0)
        wp2 = Waypoint(x=3.0, y=4.0, z=100.0)
        assert wp1.distance_2d_to(wp2) == 5.0

    def test_waypoint_to_dict(self):
        """Test serialization to dictionary."""
        wp = Waypoint(x=1.0, y=2.0, z=3.0, timestamp=10.0)
        d = wp.to_dict()
        assert d == {"x": 1.0, "y": 2.0, "z": 3.0, "timestamp": 10.0}

    def test_waypoint_from_dict(self):
        """Test deserialization from dictionary."""
        d = {"x": 1.0, "y": 2.0, "z": 3.0, "timestamp": 10.0}
        wp = Waypoint.from_dict(d)
        assert wp.x == 1.0
        assert wp.y == 2.0
        assert wp.z == 3.0
        assert wp.timestamp == 10.0

    def test_waypoint_from_dict_minimal(self):
        """Test deserialization with minimal data."""
        d = {"x": 5.0, "y": 10.0}
        wp = Waypoint.from_dict(d)
        assert wp.x == 5.0
        assert wp.y == 10.0
        assert wp.z == 0.0
        assert wp.timestamp is None

    def test_waypoint_immutable(self):
        """Test that waypoints are immutable."""
        wp = Waypoint(x=1.0, y=2.0)
        with pytest.raises(AttributeError):
            wp.x = 5.0


class TestMission:
    """Tests for Mission class."""

    def test_mission_creation(self):
        """Test basic mission creation."""
        waypoints = [
            Waypoint(x=0.0, y=0.0),
            Waypoint(x=100.0, y=100.0),
        ]
        mission = Mission.from_waypoint_list(
            drone_id="test",
            waypoints=waypoints,
            start_time=0.0,
            end_time=60.0
        )
        assert mission.drone_id == "test"
        assert len(mission.waypoints) == 2
        assert mission.start_time == 0.0
        assert mission.end_time == 60.0

    def test_mission_duration(self):
        """Test mission duration calculation."""
        mission = Mission.from_waypoint_list(
            drone_id="test",
            waypoints=[Waypoint(x=0.0, y=0.0)],
            start_time=10.0,
            end_time=70.0
        )
        assert mission.duration == 60.0

    def test_mission_total_distance(self):
        """Test total distance calculation."""
        waypoints = [
            Waypoint(x=0.0, y=0.0),
            Waypoint(x=100.0, y=0.0),
            Waypoint(x=100.0, y=100.0),
        ]
        mission = Mission.from_waypoint_list(
            drone_id="test",
            waypoints=waypoints,
            start_time=0.0,
            end_time=60.0
        )
        assert mission.total_distance == 200.0

    def test_mission_single_waypoint_distance(self):
        """Test distance with single waypoint is zero."""
        mission = Mission.from_waypoint_list(
            drone_id="test",
            waypoints=[Waypoint(x=0.0, y=0.0)],
            start_time=0.0,
            end_time=60.0
        )
        assert mission.total_distance == 0.0

    def test_mission_empty_waypoints_raises(self):
        """Test that empty waypoints raises error."""
        with pytest.raises(ValueError):
            Mission.from_waypoint_list(
                drone_id="test",
                waypoints=[],
                start_time=0.0,
                end_time=60.0
            )

    def test_mission_invalid_time_window_raises(self):
        """Test that invalid time window raises error."""
        with pytest.raises(ValueError):
            Mission.from_waypoint_list(
                drone_id="test",
                waypoints=[Waypoint(x=0.0, y=0.0)],
                start_time=60.0,
                end_time=30.0
            )

    def test_mission_serialization(self):
        """Test mission serialization round-trip."""
        mission = Mission.from_waypoint_list(
            drone_id="test",
            waypoints=[Waypoint(x=0.0, y=0.0), Waypoint(x=100.0, y=100.0)],
            start_time=0.0,
            end_time=60.0
        )
        d = mission.to_dict()
        restored = Mission.from_dict(d)
        assert restored.drone_id == mission.drone_id
        assert len(restored.waypoints) == len(mission.waypoints)


class TestFlight:
    """Tests for Flight class."""

    def test_flight_creation(self):
        """Test basic flight creation."""
        waypoints = [
            Waypoint(x=0.0, y=0.0, timestamp=0.0),
            Waypoint(x=100.0, y=100.0, timestamp=30.0),
        ]
        flight = Flight.from_waypoint_list(
            drone_id="flight_1",
            waypoints=waypoints
        )
        assert flight.drone_id == "flight_1"
        assert flight.start_time == 0.0
        assert flight.end_time == 30.0
        assert flight.duration == 30.0

    def test_flight_missing_timestamp_raises(self):
        """Test that missing timestamp raises error."""
        waypoints = [
            Waypoint(x=0.0, y=0.0, timestamp=0.0),
            Waypoint(x=100.0, y=100.0),  # Missing timestamp
        ]
        with pytest.raises(ValueError):
            Flight.from_waypoint_list(drone_id="test", waypoints=waypoints)

    def test_flight_non_monotonic_timestamps_raises(self):
        """Test that non-monotonic timestamps raise error."""
        waypoints = [
            Waypoint(x=0.0, y=0.0, timestamp=10.0),
            Waypoint(x=100.0, y=100.0, timestamp=5.0),  # Earlier than previous
        ]
        with pytest.raises(ValueError):
            Flight.from_waypoint_list(drone_id="test", waypoints=waypoints)

    def test_flight_serialization(self):
        """Test flight serialization round-trip."""
        waypoints = [
            Waypoint(x=0.0, y=0.0, timestamp=0.0),
            Waypoint(x=100.0, y=100.0, timestamp=30.0),
        ]
        flight = Flight.from_waypoint_list(drone_id="test", waypoints=waypoints)
        d = flight.to_dict()
        restored = Flight.from_dict(d)
        assert restored.drone_id == flight.drone_id
        assert restored.start_time == flight.start_time


class TestConflictInfo:
    """Tests for ConflictInfo class."""

    def test_conflict_info_creation(self):
        """Test ConflictInfo creation."""
        conflict = ConflictInfo(
            conflicting_drone_id="drone_2",
            conflict_location=(100.0, 100.0, 50.0),
            conflict_time_start=10.0,
            conflict_time_end=15.0,
            min_separation_distance=5.0,
            primary_position=(98.0, 100.0, 50.0),
            other_position=(102.0, 100.0, 50.0)
        )
        assert conflict.conflict_duration == 5.0
        assert conflict.conflict_time_window == (10.0, 15.0)

    def test_conflict_info_serialization(self):
        """Test ConflictInfo serialization."""
        conflict = ConflictInfo(
            conflicting_drone_id="drone_2",
            conflict_location=(100.0, 100.0, 50.0),
            conflict_time_start=10.0,
            conflict_time_end=15.0,
            min_separation_distance=5.0,
            primary_position=(98.0, 100.0, 50.0),
            other_position=(102.0, 100.0, 50.0)
        )
        d = conflict.to_dict()
        assert d["conflicting_drone_id"] == "drone_2"
        assert d["conflict_time_window"] == [10.0, 15.0]


class TestDeconflictionResult:
    """Tests for DeconflictionResult class."""

    def test_clear_result(self):
        """Test creating a CLEAR result."""
        result = DeconflictionResult.clear(
            checked_flights=5,
            safety_buffer=10.0,
            primary_drone_id="primary"
        )
        assert result.is_clear
        assert not result.has_conflicts
        assert result.conflict_count == 0
        assert result.status == DeconflictionStatus.CLEAR

    def test_conflict_result(self):
        """Test creating a CONFLICT result."""
        conflict = ConflictInfo(
            conflicting_drone_id="drone_2",
            conflict_location=(100.0, 100.0, 50.0),
            conflict_time_start=10.0,
            conflict_time_end=15.0,
            min_separation_distance=5.0,
            primary_position=(98.0, 100.0, 50.0),
            other_position=(102.0, 100.0, 50.0)
        )
        result = DeconflictionResult.conflict(
            conflicts=[conflict],
            checked_flights=3,
            safety_buffer=10.0,
            primary_drone_id="primary"
        )
        assert not result.is_clear
        assert result.has_conflicts
        assert result.conflict_count == 1
        assert result.conflicting_drone_ids == ["drone_2"]

    def test_result_serialization(self):
        """Test result serialization."""
        result = DeconflictionResult.clear(
            checked_flights=2,
            safety_buffer=10.0,
            primary_drone_id="test"
        )
        d = result.to_dict()
        assert d["status"] == "CLEAR"
        assert d["conflict_count"] == 0


class TestTimeWindow:
    """Tests for TimeWindow class."""

    def test_time_window_creation(self):
        """Test TimeWindow creation."""
        tw = TimeWindow(start=0.0, end=60.0)
        assert tw.start == 0.0
        assert tw.end == 60.0
        assert tw.duration == 60.0

    def test_time_window_invalid_raises(self):
        """Test that invalid window raises error."""
        with pytest.raises(ValueError):
            TimeWindow(start=60.0, end=30.0)

    def test_time_window_overlaps(self):
        """Test overlap detection."""
        tw1 = TimeWindow(start=0.0, end=30.0)
        tw2 = TimeWindow(start=20.0, end=50.0)
        tw3 = TimeWindow(start=40.0, end=60.0)

        assert tw1.overlaps(tw2)
        assert tw2.overlaps(tw1)
        assert not tw1.overlaps(tw3)

    def test_time_window_intersection(self):
        """Test intersection calculation."""
        tw1 = TimeWindow(start=0.0, end=30.0)
        tw2 = TimeWindow(start=20.0, end=50.0)

        intersection = tw1.intersection(tw2)
        assert intersection is not None
        assert intersection.start == 20.0
        assert intersection.end == 30.0

    def test_time_window_no_intersection(self):
        """Test no intersection returns None."""
        tw1 = TimeWindow(start=0.0, end=30.0)
        tw2 = TimeWindow(start=40.0, end=60.0)

        assert tw1.intersection(tw2) is None

    def test_time_window_contains(self):
        """Test contains point check."""
        tw = TimeWindow(start=10.0, end=50.0)
        assert tw.contains(10.0)
        assert tw.contains(30.0)
        assert tw.contains(50.0)
        assert not tw.contains(5.0)
        assert not tw.contains(55.0)
