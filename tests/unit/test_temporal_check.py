"""
Tests for Temporal Check module.

Tests time window overlap detection and temporal analysis.
"""

import pytest
from src.core.models import Waypoint, Mission, Flight, TimeWindow
from src.core.trajectory import Trajectory
from src.core.temporal_check import (
    TemporalChecker,
    TemporalConflictWindow,
    check_temporal_overlap,
    has_temporal_overlap,
)


# ==================== Fixtures ====================

@pytest.fixture
def checker():
    return TemporalChecker()


@pytest.fixture
def window_0_10():
    return TimeWindow(0.0, 10.0)


@pytest.fixture
def window_5_15():
    return TimeWindow(5.0, 15.0)


@pytest.fixture
def window_20_30():
    return TimeWindow(20.0, 30.0)


@pytest.fixture
def primary_trajectory():
    mission = Mission.from_waypoint_list(
        drone_id="primary",
        waypoints=[
            Waypoint(x=0.0, y=0.0, z=50.0),
            Waypoint(x=100.0, y=100.0, z=50.0),
        ],
        start_time=0.0,
        end_time=40.0
    )
    return Trajectory.from_mission(mission)


# ==================== Time Window Overlap Tests ====================

class TestTimeWindowOverlap:
    """Tests for time window overlap detection."""

    def test_overlapping_windows(self, checker, window_0_10, window_5_15):
        has_overlap, start, end = checker.check_overlap(window_0_10, window_5_15)

        assert has_overlap
        assert start == 5.0
        assert end == 10.0

    def test_non_overlapping_windows(self, checker, window_0_10, window_20_30):
        has_overlap, start, end = checker.check_overlap(window_0_10, window_20_30)

        assert not has_overlap

    def test_contained_window(self, checker):
        outer = TimeWindow(0.0, 20.0)
        inner = TimeWindow(5.0, 15.0)

        has_overlap, start, end = checker.check_overlap(outer, inner)

        assert has_overlap
        assert start == 5.0 and end == 15.0

    def test_identical_windows(self, checker, window_0_10):
        has_overlap, start, end = checker.check_overlap(window_0_10, window_0_10)

        assert has_overlap
        assert end - start == 10.0

    def test_adjacent_windows(self, checker):
        window_a = TimeWindow(0.0, 10.0)
        window_b = TimeWindow(10.0, 20.0)

        has_overlap, _, _ = checker.check_overlap(window_a, window_b)

        # Adjacent windows don't overlap (they meet)
        assert not has_overlap


# ==================== Trajectory Overlap Tests ====================

class TestTrajectoryOverlap:
    """Tests for trajectory temporal overlap."""

    def test_overlapping_trajectories(self, checker, primary_trajectory):
        flight = Flight.from_waypoint_list(
            drone_id="other",
            waypoints=[
                Waypoint(x=0.0, y=0.0, z=50.0, timestamp=20.0),
                Waypoint(x=100.0, y=100.0, z=50.0, timestamp=60.0),
            ]
        )
        other = Trajectory.from_flight(flight)

        has_overlap, start, end = checker.check_trajectory_overlap(primary_trajectory, other)

        assert has_overlap
        assert start == 20.0
        assert end == 40.0

    def test_non_overlapping_trajectories(self, checker, primary_trajectory):
        flight = Flight.from_waypoint_list(
            drone_id="future",
            waypoints=[
                Waypoint(x=0.0, y=0.0, z=50.0, timestamp=100.0),
                Waypoint(x=100.0, y=100.0, z=50.0, timestamp=140.0),
            ]
        )
        future = Trajectory.from_flight(flight)

        has_overlap, _, _ = checker.check_trajectory_overlap(primary_trajectory, future)

        assert not has_overlap

    def test_get_overlap_window(self, checker, primary_trajectory):
        flight = Flight.from_waypoint_list(
            drone_id="other",
            waypoints=[
                Waypoint(x=0.0, y=0.0, z=50.0, timestamp=20.0),
                Waypoint(x=100.0, y=100.0, z=50.0, timestamp=60.0),
            ]
        )
        other = Trajectory.from_flight(flight)

        window = checker.get_overlap_window(primary_trajectory, other)

        assert window is not None
        assert window.start == 20.0
        assert window.end == 40.0


# ==================== Conflict Window Tests ====================

class TestConflictWindows:
    """Tests for conflict window creation and merging."""

    def test_create_conflict_windows(self, checker):
        samples = [
            (1.0, 5.0, "drone1"),
            (1.1, 4.0, "drone1"),
            (1.2, 3.0, "drone1"),
            (5.0, 6.0, "drone1"),  # Gap - new window
            (5.1, 5.0, "drone1"),
        ]

        windows = checker.create_conflict_windows(samples, "drone1")

        # Should create 2 windows (gap at 1.2 -> 5.0 > merge_gap)
        assert len(windows) == 2

    def test_conflict_window_properties(self):
        window = TemporalConflictWindow(
            start_time=10.0,
            end_time=20.0,
            drone_id="test",
            min_distance_time=15.0,
            min_distance=5.0
        )

        assert window.duration == 10.0

    def test_window_overlap_detection(self):
        window1 = TemporalConflictWindow(start_time=0.0, end_time=10.0, drone_id="a")
        window2 = TemporalConflictWindow(start_time=5.0, end_time=15.0, drone_id="a")
        window3 = TemporalConflictWindow(start_time=20.0, end_time=30.0, drone_id="a")

        assert window1.overlaps_with(window2)
        assert not window1.overlaps_with(window3)

    def test_merge_windows_list(self, checker):
        windows = [
            TemporalConflictWindow(start_time=0.0, end_time=10.0, drone_id="a"),
            TemporalConflictWindow(start_time=8.0, end_time=15.0, drone_id="a"),
            TemporalConflictWindow(start_time=30.0, end_time=40.0, drone_id="a"),
        ]

        merged = checker.merge_conflict_windows(windows)

        assert len(merged) == 2  # First two merge, third separate


# ==================== Temporal Gaps Tests ====================

class TestTemporalGaps:
    """Tests for finding safe time gaps."""

    def test_find_gaps(self, checker):
        windows = [
            TemporalConflictWindow(start_time=10.0, end_time=20.0, drone_id="a"),
            TemporalConflictWindow(start_time=30.0, end_time=40.0, drone_id="a"),
        ]
        total_window = TimeWindow(0.0, 50.0)

        gaps = checker.find_temporal_gaps(windows, total_window)

        assert len(gaps) == 3  # Before, between, after conflicts
        assert gaps[0].start == 0.0 and gaps[0].end == 10.0
        assert gaps[1].start == 20.0 and gaps[1].end == 30.0
        assert gaps[2].start == 40.0 and gaps[2].end == 50.0

    def test_no_conflicts_returns_full_window(self, checker):
        total_window = TimeWindow(0.0, 50.0)
        gaps = checker.find_temporal_gaps([], total_window)

        assert len(gaps) == 1
        assert gaps[0].start == 0.0 and gaps[0].end == 50.0


# ==================== Convenience Function Tests ====================

class TestConvenienceFunctions:
    """Tests for convenience functions."""

    def test_check_temporal_overlap_function(self, primary_trajectory):
        flight = Flight.from_waypoint_list(
            drone_id="other",
            waypoints=[
                Waypoint(x=0.0, y=0.0, z=50.0, timestamp=20.0),
                Waypoint(x=100.0, y=100.0, z=50.0, timestamp=60.0),
            ]
        )
        other = Trajectory.from_flight(flight)

        window = check_temporal_overlap(primary_trajectory, other)

        assert window is not None
        assert window.start == 20.0

    def test_has_temporal_overlap_function(self, primary_trajectory):
        flight_overlap = Flight.from_waypoint_list(
            drone_id="other",
            waypoints=[
                Waypoint(x=0.0, y=0.0, z=50.0, timestamp=20.0),
                Waypoint(x=100.0, y=100.0, z=50.0, timestamp=60.0),
            ]
        )
        flight_no_overlap = Flight.from_waypoint_list(
            drone_id="future",
            waypoints=[
                Waypoint(x=0.0, y=0.0, z=50.0, timestamp=100.0),
                Waypoint(x=100.0, y=100.0, z=50.0, timestamp=140.0),
            ]
        )

        assert has_temporal_overlap(primary_trajectory, Trajectory.from_flight(flight_overlap))
        assert not has_temporal_overlap(primary_trajectory, Trajectory.from_flight(flight_no_overlap))
