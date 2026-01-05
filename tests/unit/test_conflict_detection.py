"""
Unit tests for conflict detection module.
"""

import pytest
import math

from src.core.models import Waypoint, Mission, Flight
from src.core.trajectory import Trajectory
from src.core.conflict_detection import (
    ConflictDetector, ConflictSample, ConflictWindow,
    detect_all_conflicts, check_trajectories_conflict
)


class TestConflictDetectorInit:
    """Tests for ConflictDetector initialization."""

    def test_default_initialization(self):
        """Test default parameters."""
        detector = ConflictDetector()
        assert detector.safety_buffer == 10.0
        assert detector.time_resolution == 0.1

    def test_custom_initialization(self):
        """Test custom parameters."""
        detector = ConflictDetector(safety_buffer=20.0, time_resolution=0.5)
        assert detector.safety_buffer == 20.0
        assert detector.time_resolution == 0.5

    def test_invalid_safety_buffer(self):
        """Test that non-positive safety buffer raises error."""
        with pytest.raises(ValueError):
            ConflictDetector(safety_buffer=0.0)
        with pytest.raises(ValueError):
            ConflictDetector(safety_buffer=-5.0)

    def test_invalid_time_resolution(self):
        """Test that non-positive time resolution raises error."""
        with pytest.raises(ValueError):
            ConflictDetector(time_resolution=0.0)
        with pytest.raises(ValueError):
            ConflictDetector(time_resolution=-0.1)


class TestNoConflictScenarios:
    """Tests for scenarios with no conflicts."""

    def test_no_temporal_overlap(self):
        """Test that non-overlapping times produce no conflicts."""
        # Primary: 0-60s
        primary_mission = Mission.from_waypoint_list(
            drone_id="primary",
            waypoints=[Waypoint(x=0.0, y=0.0), Waypoint(x=100.0, y=0.0)],
            start_time=0.0,
            end_time=60.0
        )
        primary = Trajectory.from_mission(primary_mission)

        # Other: 120-180s (no temporal overlap)
        other_flight = Flight.from_waypoint_list(
            drone_id="other",
            waypoints=[
                Waypoint(x=0.0, y=0.0, timestamp=120.0),
                Waypoint(x=100.0, y=0.0, timestamp=180.0)
            ]
        )
        other = Trajectory.from_flight(other_flight)

        detector = ConflictDetector(safety_buffer=10.0)
        conflicts, metrics = detector.detect_conflicts(primary, [other])

        assert len(conflicts) == 0

    def test_spatial_separation(self):
        """Test that spatially separated trajectories produce no conflicts."""
        # Primary: y=0
        primary_mission = Mission.from_waypoint_list(
            drone_id="primary",
            waypoints=[Waypoint(x=0.0, y=0.0), Waypoint(x=100.0, y=0.0)],
            start_time=0.0,
            end_time=60.0
        )
        primary = Trajectory.from_mission(primary_mission)

        # Other: y=100 (far from primary)
        other_flight = Flight.from_waypoint_list(
            drone_id="other",
            waypoints=[
                Waypoint(x=0.0, y=100.0, timestamp=0.0),
                Waypoint(x=100.0, y=100.0, timestamp=60.0)
            ]
        )
        other = Trajectory.from_flight(other_flight)

        detector = ConflictDetector(safety_buffer=10.0)
        conflicts, _ = detector.detect_conflicts(primary, [other])

        assert len(conflicts) == 0

    def test_altitude_separation(self):
        """Test that altitude-separated trajectories produce no conflicts."""
        # Primary: z=50
        primary_mission = Mission.from_waypoint_list(
            drone_id="primary",
            waypoints=[Waypoint(x=0.0, y=0.0, z=50.0), Waypoint(x=100.0, y=0.0, z=50.0)],
            start_time=0.0,
            end_time=60.0
        )
        primary = Trajectory.from_mission(primary_mission)

        # Other: z=100 (30m above, with 10m buffer = safe)
        other_flight = Flight.from_waypoint_list(
            drone_id="other",
            waypoints=[
                Waypoint(x=0.0, y=0.0, z=80.0, timestamp=0.0),
                Waypoint(x=100.0, y=0.0, z=80.0, timestamp=60.0)
            ]
        )
        other = Trajectory.from_flight(other_flight)

        detector = ConflictDetector(safety_buffer=10.0)
        conflicts, _ = detector.detect_conflicts(primary, [other])

        assert len(conflicts) == 0

    def test_exactly_at_buffer_boundary(self):
        """Test trajectories exactly at safety buffer distance."""
        # Primary: y=0
        primary_mission = Mission.from_waypoint_list(
            drone_id="primary",
            waypoints=[Waypoint(x=0.0, y=0.0), Waypoint(x=100.0, y=0.0)],
            start_time=0.0,
            end_time=60.0
        )
        primary = Trajectory.from_mission(primary_mission)

        # Other: y=10 (exactly at 10m buffer boundary)
        other_flight = Flight.from_waypoint_list(
            drone_id="other",
            waypoints=[
                Waypoint(x=0.0, y=10.0, timestamp=0.0),
                Waypoint(x=100.0, y=10.0, timestamp=60.0)
            ]
        )
        other = Trajectory.from_flight(other_flight)

        detector = ConflictDetector(safety_buffer=10.0)
        conflicts, _ = detector.detect_conflicts(primary, [other])

        # At exactly 10m, distance is NOT less than buffer, so NO conflict
        assert len(conflicts) == 0


class TestConflictScenarios:
    """Tests for scenarios with conflicts."""

    def test_head_on_collision(self):
        """Test head-on collision detection."""
        # Primary: west to east
        primary_mission = Mission.from_waypoint_list(
            drone_id="primary",
            waypoints=[Waypoint(x=0.0, y=0.0), Waypoint(x=100.0, y=0.0)],
            start_time=0.0,
            end_time=60.0
        )
        primary = Trajectory.from_mission(primary_mission)

        # Other: east to west on same path
        other_flight = Flight.from_waypoint_list(
            drone_id="other",
            waypoints=[
                Waypoint(x=100.0, y=0.0, timestamp=0.0),
                Waypoint(x=0.0, y=0.0, timestamp=60.0)
            ]
        )
        other = Trajectory.from_flight(other_flight)

        detector = ConflictDetector(safety_buffer=10.0)
        conflicts, _ = detector.detect_conflicts(primary, [other])

        assert len(conflicts) > 0
        assert conflicts[0].conflicting_drone_id == "other"

    def test_crossing_paths(self):
        """Test crossing path detection."""
        # Primary: diagonal SW to NE
        primary_mission = Mission.from_waypoint_list(
            drone_id="primary",
            waypoints=[Waypoint(x=0.0, y=0.0), Waypoint(x=100.0, y=100.0)],
            start_time=0.0,
            end_time=60.0
        )
        primary = Trajectory.from_mission(primary_mission)

        # Other: diagonal NW to SE
        other_flight = Flight.from_waypoint_list(
            drone_id="other",
            waypoints=[
                Waypoint(x=0.0, y=100.0, timestamp=0.0),
                Waypoint(x=100.0, y=0.0, timestamp=60.0)
            ]
        )
        other = Trajectory.from_flight(other_flight)

        detector = ConflictDetector(safety_buffer=10.0)
        conflicts, _ = detector.detect_conflicts(primary, [other])

        # Should detect conflict at/near center (50, 50)
        assert len(conflicts) > 0
        loc = conflicts[0].conflict_location
        assert 40 < loc[0] < 60  # Near center
        assert 40 < loc[1] < 60

    def test_near_miss_within_buffer(self):
        """Test near miss detection (within buffer)."""
        # Primary: y=0
        primary_mission = Mission.from_waypoint_list(
            drone_id="primary",
            waypoints=[Waypoint(x=0.0, y=0.0), Waypoint(x=100.0, y=0.0)],
            start_time=0.0,
            end_time=60.0
        )
        primary = Trajectory.from_mission(primary_mission)

        # Other: y=5 (5m apart, within 10m buffer)
        other_flight = Flight.from_waypoint_list(
            drone_id="other",
            waypoints=[
                Waypoint(x=0.0, y=5.0, timestamp=0.0),
                Waypoint(x=100.0, y=5.0, timestamp=60.0)
            ]
        )
        other = Trajectory.from_flight(other_flight)

        detector = ConflictDetector(safety_buffer=10.0)
        conflicts, _ = detector.detect_conflicts(primary, [other])

        assert len(conflicts) > 0
        assert conflicts[0].min_separation_distance < 10.0

    def test_multiple_conflicts_multiple_drones(self):
        """Test detection of conflicts with multiple drones."""
        # Primary: long path
        primary_mission = Mission.from_waypoint_list(
            drone_id="primary",
            waypoints=[Waypoint(x=0.0, y=0.0), Waypoint(x=200.0, y=0.0)],
            start_time=0.0,
            end_time=120.0
        )
        primary = Trajectory.from_mission(primary_mission)

        # Other 1: crosses at x=50
        other1 = Flight.from_waypoint_list(
            drone_id="other1",
            waypoints=[
                Waypoint(x=50.0, y=-50.0, timestamp=20.0),
                Waypoint(x=50.0, y=50.0, timestamp=40.0)
            ]
        )

        # Other 2: crosses at x=150
        other2 = Flight.from_waypoint_list(
            drone_id="other2",
            waypoints=[
                Waypoint(x=150.0, y=-50.0, timestamp=80.0),
                Waypoint(x=150.0, y=50.0, timestamp=100.0)
            ]
        )

        detector = ConflictDetector(safety_buffer=10.0)
        traj1 = Trajectory.from_flight(other1)
        traj2 = Trajectory.from_flight(other2)
        conflicts, _ = detector.detect_conflicts(primary, [traj1, traj2])

        # Should have conflicts with both drones
        conflicting_ids = {c.conflicting_drone_id for c in conflicts}
        assert "other1" in conflicting_ids
        assert "other2" in conflicting_ids


class TestConflictSample:
    """Tests for ConflictSample class."""

    def test_conflict_location_midpoint(self):
        """Test that conflict location is midpoint of positions."""
        sample = ConflictSample(
            time=10.0,
            distance=5.0,
            primary_position=(0.0, 0.0, 50.0),
            other_position=(10.0, 0.0, 50.0)
        )
        assert sample.conflict_location == (5.0, 0.0, 50.0)


class TestConflictWindow:
    """Tests for ConflictWindow class."""

    def test_window_time_range(self):
        """Test time range calculation from samples."""
        window = ConflictWindow(drone_id="test")
        window.samples = [
            ConflictSample(time=10.0, distance=5.0,
                          primary_position=(0, 0, 0), other_position=(5, 0, 0)),
            ConflictSample(time=15.0, distance=4.0,
                          primary_position=(0, 0, 0), other_position=(4, 0, 0)),
            ConflictSample(time=20.0, distance=6.0,
                          primary_position=(0, 0, 0), other_position=(6, 0, 0)),
        ]
        assert window.start_time == 10.0
        assert window.end_time == 20.0
        assert window.duration == 10.0

    def test_window_min_distance(self):
        """Test minimum distance tracking."""
        window = ConflictWindow(drone_id="test")
        window.samples = [
            ConflictSample(time=10.0, distance=5.0,
                          primary_position=(0, 0, 0), other_position=(5, 0, 0)),
            ConflictSample(time=15.0, distance=3.0,
                          primary_position=(0, 0, 0), other_position=(3, 0, 0)),
            ConflictSample(time=20.0, distance=6.0,
                          primary_position=(0, 0, 0), other_position=(6, 0, 0)),
        ]
        assert window.min_distance == 3.0
        assert window.min_distance_sample.time == 15.0


class TestConflictMerging:
    """Tests for conflict sample merging."""

    def test_consecutive_samples_merged(self):
        """Test that consecutive samples are merged into one window."""
        primary_mission = Mission.from_waypoint_list(
            drone_id="primary",
            waypoints=[Waypoint(x=0.0, y=0.0), Waypoint(x=100.0, y=0.0)],
            start_time=0.0,
            end_time=60.0
        )
        primary = Trajectory.from_mission(primary_mission)

        # Parallel path very close
        other_flight = Flight.from_waypoint_list(
            drone_id="other",
            waypoints=[
                Waypoint(x=0.0, y=2.0, timestamp=0.0),
                Waypoint(x=100.0, y=2.0, timestamp=60.0)
            ]
        )
        other = Trajectory.from_flight(other_flight)

        detector = ConflictDetector(safety_buffer=10.0)
        conflicts, _ = detector.detect_conflicts(primary, [other])

        # Should be one merged conflict window, not many separate ones
        assert len(conflicts) == 1
        # Window should span most of the trajectory
        assert conflicts[0].conflict_duration > 30.0


class TestMinimumSeparation:
    """Tests for minimum separation finding."""

    def test_find_minimum_separation(self):
        """Test finding minimum separation distance."""
        primary_mission = Mission.from_waypoint_list(
            drone_id="primary",
            waypoints=[Waypoint(x=0.0, y=0.0), Waypoint(x=100.0, y=0.0)],
            start_time=0.0,
            end_time=60.0
        )
        primary = Trajectory.from_mission(primary_mission)

        other_flight = Flight.from_waypoint_list(
            drone_id="other",
            waypoints=[
                Waypoint(x=50.0, y=15.0, timestamp=0.0),
                Waypoint(x=50.0, y=15.0, timestamp=60.0)
            ]
        )
        other = Trajectory.from_flight(other_flight)

        detector = ConflictDetector(safety_buffer=10.0)
        min_dist, min_time = detector.find_minimum_separation(primary, other)

        assert min_dist is not None
        assert abs(min_dist - 15.0) < 1.0  # Close to 15m
        assert 20 < min_time < 40  # Around when primary passes x=50


class TestConvenienceFunctions:
    """Tests for convenience functions."""

    def test_detect_all_conflicts(self):
        """Test detect_all_conflicts convenience function."""
        primary_mission = Mission.from_waypoint_list(
            drone_id="primary",
            waypoints=[Waypoint(x=0.0, y=0.0), Waypoint(x=100.0, y=0.0)],
            start_time=0.0,
            end_time=60.0
        )
        primary = Trajectory.from_mission(primary_mission)

        other_flight = Flight.from_waypoint_list(
            drone_id="other",
            waypoints=[
                Waypoint(x=50.0, y=0.0, timestamp=0.0),
                Waypoint(x=50.0, y=0.0, timestamp=60.0)
            ]
        )
        other = Trajectory.from_flight(other_flight)

        conflicts = detect_all_conflicts(primary, [other], safety_buffer=10.0)
        assert len(conflicts) > 0

    def test_check_trajectories_conflict(self):
        """Test check_trajectories_conflict convenience function."""
        primary_mission = Mission.from_waypoint_list(
            drone_id="primary",
            waypoints=[Waypoint(x=0.0, y=0.0), Waypoint(x=100.0, y=0.0)],
            start_time=0.0,
            end_time=60.0
        )
        primary = Trajectory.from_mission(primary_mission)

        # Conflicting
        conflict_flight = Flight.from_waypoint_list(
            drone_id="conflict",
            waypoints=[
                Waypoint(x=50.0, y=0.0, timestamp=0.0),
                Waypoint(x=50.0, y=0.0, timestamp=60.0)
            ]
        )
        conflict_traj = Trajectory.from_flight(conflict_flight)

        # Non-conflicting
        safe_flight = Flight.from_waypoint_list(
            drone_id="safe",
            waypoints=[
                Waypoint(x=50.0, y=100.0, timestamp=0.0),
                Waypoint(x=50.0, y=100.0, timestamp=60.0)
            ]
        )
        safe_traj = Trajectory.from_flight(safe_flight)

        assert check_trajectories_conflict(primary, conflict_traj, safety_buffer=10.0)
        assert not check_trajectories_conflict(primary, safe_traj, safety_buffer=10.0)


class TestEdgeCases:
    """Tests for edge cases."""

    def test_single_waypoint_hover(self):
        """Test conflict detection with hovering drone."""
        # Primary passes through point where drone is hovering
        primary_mission = Mission.from_waypoint_list(
            drone_id="primary",
            waypoints=[Waypoint(x=0.0, y=0.0), Waypoint(x=100.0, y=0.0)],
            start_time=0.0,
            end_time=60.0
        )
        primary = Trajectory.from_mission(primary_mission)

        # Hovering at x=50 (in primary's path)
        hover_flight = Flight.from_waypoint_list(
            drone_id="hover",
            waypoints=[
                Waypoint(x=50.0, y=0.0, timestamp=0.0),
                Waypoint(x=50.0, y=0.0, timestamp=60.0)
            ]
        )
        hover = Trajectory.from_flight(hover_flight)

        detector = ConflictDetector(safety_buffer=10.0)
        conflicts, _ = detector.detect_conflicts(primary, [hover])

        assert len(conflicts) > 0

    def test_empty_other_flights(self):
        """Test with no other flights."""
        primary_mission = Mission.from_waypoint_list(
            drone_id="primary",
            waypoints=[Waypoint(x=0.0, y=0.0), Waypoint(x=100.0, y=0.0)],
            start_time=0.0,
            end_time=60.0
        )
        primary = Trajectory.from_mission(primary_mission)

        detector = ConflictDetector(safety_buffer=10.0)
        conflicts, _ = detector.detect_conflicts(primary, [])

        assert len(conflicts) == 0

    def test_very_short_overlap(self):
        """Test with minimal temporal overlap."""
        primary_mission = Mission.from_waypoint_list(
            drone_id="primary",
            waypoints=[Waypoint(x=0.0, y=0.0), Waypoint(x=100.0, y=0.0)],
            start_time=0.0,
            end_time=60.0
        )
        primary = Trajectory.from_mission(primary_mission)

        # Only overlaps for last 0.1 seconds
        other_flight = Flight.from_waypoint_list(
            drone_id="other",
            waypoints=[
                Waypoint(x=100.0, y=0.0, timestamp=59.9),
                Waypoint(x=100.0, y=0.0, timestamp=120.0)
            ]
        )
        other = Trajectory.from_flight(other_flight)

        detector = ConflictDetector(safety_buffer=10.0, time_resolution=0.1)
        conflicts, _ = detector.detect_conflicts(primary, [other])

        # Should still detect the brief conflict
        assert len(conflicts) > 0
