"""
Unit tests for interpolation module.
"""

import pytest
import math

from src.core.models import Waypoint
from src.core.interpolation import (
    lerp, clamp, interpolate_position, interpolate_waypoint,
    calculate_segment_distances, calculate_cumulative_distances,
    distribute_timestamps_by_distance, create_segments_from_waypoints,
    find_segment_at_time, interpolate_position_at_time, sample_trajectory,
    calculate_distance_3d, calculate_distance_2d, midpoint,
    InterpolationSegment
)


class TestBasicMath:
    """Tests for basic math functions."""

    def test_lerp_at_zero(self):
        """Test lerp at t=0 returns start value."""
        assert lerp(0.0, 100.0, 0.0) == 0.0

    def test_lerp_at_one(self):
        """Test lerp at t=1 returns end value."""
        assert lerp(0.0, 100.0, 1.0) == 100.0

    def test_lerp_at_half(self):
        """Test lerp at t=0.5 returns midpoint."""
        assert lerp(0.0, 100.0, 0.5) == 50.0

    def test_lerp_negative_values(self):
        """Test lerp with negative values."""
        assert lerp(-100.0, 100.0, 0.5) == 0.0

    def test_clamp_within_range(self):
        """Test clamp returns value when within range."""
        assert clamp(50.0, 0.0, 100.0) == 50.0

    def test_clamp_below_min(self):
        """Test clamp returns min when below range."""
        assert clamp(-10.0, 0.0, 100.0) == 0.0

    def test_clamp_above_max(self):
        """Test clamp returns max when above range."""
        assert clamp(150.0, 0.0, 100.0) == 100.0

    def test_calculate_distance_3d(self):
        """Test 3D distance calculation."""
        pos1 = (0.0, 0.0, 0.0)
        pos2 = (3.0, 4.0, 0.0)
        assert calculate_distance_3d(pos1, pos2) == 5.0

    def test_calculate_distance_3d_with_z(self):
        """Test 3D distance with z component."""
        pos1 = (0.0, 0.0, 0.0)
        pos2 = (0.0, 0.0, 10.0)
        assert calculate_distance_3d(pos1, pos2) == 10.0

    def test_calculate_distance_2d(self):
        """Test 2D distance calculation."""
        pos1 = (0.0, 0.0, 100.0)  # z ignored
        pos2 = (3.0, 4.0, 200.0)  # z ignored
        assert calculate_distance_2d(pos1, pos2) == 5.0

    def test_midpoint(self):
        """Test midpoint calculation."""
        pos1 = (0.0, 0.0, 0.0)
        pos2 = (10.0, 20.0, 30.0)
        assert midpoint(pos1, pos2) == (5.0, 10.0, 15.0)


class TestInterpolatePosition:
    """Tests for position interpolation."""

    def test_interpolate_at_start(self):
        """Test interpolation at t=0 returns start position."""
        start = Waypoint(x=0.0, y=0.0, z=0.0)
        end = Waypoint(x=100.0, y=100.0, z=100.0)
        pos = interpolate_position(start, end, 0.0)
        assert pos == (0.0, 0.0, 0.0)

    def test_interpolate_at_end(self):
        """Test interpolation at t=1 returns end position."""
        start = Waypoint(x=0.0, y=0.0, z=0.0)
        end = Waypoint(x=100.0, y=100.0, z=100.0)
        pos = interpolate_position(start, end, 1.0)
        assert pos == (100.0, 100.0, 100.0)

    def test_interpolate_at_midpoint(self):
        """Test interpolation at t=0.5 returns midpoint."""
        start = Waypoint(x=0.0, y=0.0, z=0.0)
        end = Waypoint(x=100.0, y=100.0, z=100.0)
        pos = interpolate_position(start, end, 0.5)
        assert pos == (50.0, 50.0, 50.0)

    def test_interpolate_clamps_t(self):
        """Test that t is clamped to [0, 1]."""
        start = Waypoint(x=0.0, y=0.0, z=0.0)
        end = Waypoint(x=100.0, y=100.0, z=100.0)

        pos_low = interpolate_position(start, end, -0.5)
        assert pos_low == (0.0, 0.0, 0.0)

        pos_high = interpolate_position(start, end, 1.5)
        assert pos_high == (100.0, 100.0, 100.0)

    def test_interpolate_waypoint(self):
        """Test creating interpolated waypoint."""
        start = Waypoint(x=0.0, y=0.0, z=0.0)
        end = Waypoint(x=100.0, y=100.0, z=100.0)
        wp = interpolate_waypoint(start, end, 0.5, timestamp=15.0)
        assert wp.x == 50.0
        assert wp.y == 50.0
        assert wp.z == 50.0
        assert wp.timestamp == 15.0


class TestSegmentDistances:
    """Tests for distance calculations."""

    def test_segment_distances_empty(self):
        """Test empty waypoint list returns empty distances."""
        assert calculate_segment_distances([]) == []

    def test_segment_distances_single(self):
        """Test single waypoint returns empty distances."""
        wps = [Waypoint(x=0.0, y=0.0)]
        assert calculate_segment_distances(wps) == []

    def test_segment_distances_two_points(self):
        """Test distance between two points."""
        wps = [
            Waypoint(x=0.0, y=0.0),
            Waypoint(x=100.0, y=0.0),
        ]
        distances = calculate_segment_distances(wps)
        assert len(distances) == 1
        assert distances[0] == 100.0

    def test_segment_distances_multiple(self):
        """Test distances for multiple segments."""
        wps = [
            Waypoint(x=0.0, y=0.0),
            Waypoint(x=100.0, y=0.0),
            Waypoint(x=100.0, y=100.0),
        ]
        distances = calculate_segment_distances(wps)
        assert distances == [100.0, 100.0]

    def test_cumulative_distances(self):
        """Test cumulative distance calculation."""
        wps = [
            Waypoint(x=0.0, y=0.0),
            Waypoint(x=100.0, y=0.0),
            Waypoint(x=100.0, y=100.0),
        ]
        cumulative = calculate_cumulative_distances(wps)
        assert cumulative == [0.0, 100.0, 200.0]

    def test_cumulative_distances_single(self):
        """Test cumulative with single waypoint."""
        wps = [Waypoint(x=0.0, y=0.0)]
        assert calculate_cumulative_distances(wps) == [0.0]


class TestTimestampDistribution:
    """Tests for timestamp distribution."""

    def test_distribute_timestamps_two_points(self):
        """Test timestamp distribution with two points."""
        wps = [
            Waypoint(x=0.0, y=0.0),
            Waypoint(x=100.0, y=0.0),
        ]
        timestamps = distribute_timestamps_by_distance(wps, 0.0, 60.0)
        assert timestamps == [0.0, 60.0]

    def test_distribute_timestamps_equal_segments(self):
        """Test distribution with equal segment lengths."""
        wps = [
            Waypoint(x=0.0, y=0.0),
            Waypoint(x=100.0, y=0.0),
            Waypoint(x=200.0, y=0.0),
        ]
        timestamps = distribute_timestamps_by_distance(wps, 0.0, 60.0)
        assert timestamps == [0.0, 30.0, 60.0]

    def test_distribute_timestamps_unequal_segments(self):
        """Test distribution with unequal segment lengths."""
        wps = [
            Waypoint(x=0.0, y=0.0),
            Waypoint(x=100.0, y=0.0),  # 100m
            Waypoint(x=100.0, y=200.0),  # 200m
        ]
        timestamps = distribute_timestamps_by_distance(wps, 0.0, 90.0)
        # Total: 300m, first segment 100m = 1/3, second 200m = 2/3
        assert timestamps[0] == 0.0
        assert abs(timestamps[1] - 30.0) < 0.001  # 100/300 * 90 = 30
        assert timestamps[2] == 90.0

    def test_distribute_timestamps_single_point(self):
        """Test distribution with single waypoint."""
        wps = [Waypoint(x=0.0, y=0.0)]
        timestamps = distribute_timestamps_by_distance(wps, 0.0, 60.0)
        assert timestamps == [0.0]

    def test_distribute_timestamps_stationary(self):
        """Test distribution with all points at same location."""
        wps = [
            Waypoint(x=0.0, y=0.0),
            Waypoint(x=0.0, y=0.0),
            Waypoint(x=0.0, y=0.0),
        ]
        timestamps = distribute_timestamps_by_distance(wps, 0.0, 60.0)
        # Should distribute evenly
        assert timestamps == [0.0, 30.0, 60.0]


class TestInterpolationSegment:
    """Tests for InterpolationSegment class."""

    def test_segment_properties(self):
        """Test segment property calculations."""
        segment = InterpolationSegment(
            start_waypoint=Waypoint(x=0.0, y=0.0),
            end_waypoint=Waypoint(x=100.0, y=0.0),
            start_time=0.0,
            end_time=20.0
        )
        assert segment.duration == 20.0
        assert segment.distance == 100.0
        assert segment.speed == 5.0  # 100m / 20s

    def test_segment_contains_time(self):
        """Test time containment check."""
        segment = InterpolationSegment(
            start_waypoint=Waypoint(x=0.0, y=0.0),
            end_waypoint=Waypoint(x=100.0, y=0.0),
            start_time=10.0,
            end_time=30.0
        )
        assert segment.contains_time(10.0)
        assert segment.contains_time(20.0)
        assert segment.contains_time(30.0)
        assert not segment.contains_time(5.0)
        assert not segment.contains_time(35.0)


class TestSegmentOperations:
    """Tests for segment creation and lookup."""

    def test_create_segments(self):
        """Test segment creation from waypoints."""
        wps = [
            Waypoint(x=0.0, y=0.0),
            Waypoint(x=100.0, y=0.0),
            Waypoint(x=100.0, y=100.0),
        ]
        timestamps = [0.0, 30.0, 60.0]
        segments = create_segments_from_waypoints(wps, timestamps)

        assert len(segments) == 2
        assert segments[0].start_time == 0.0
        assert segments[0].end_time == 30.0
        assert segments[1].start_time == 30.0
        assert segments[1].end_time == 60.0

    def test_find_segment_at_time(self):
        """Test finding segment at specific time."""
        wps = [
            Waypoint(x=0.0, y=0.0),
            Waypoint(x=100.0, y=0.0),
            Waypoint(x=200.0, y=0.0),
        ]
        timestamps = [0.0, 30.0, 60.0]
        segments = create_segments_from_waypoints(wps, timestamps)

        seg = find_segment_at_time(segments, 15.0)
        assert seg is not None
        assert seg.start_time == 0.0

        seg = find_segment_at_time(segments, 45.0)
        assert seg is not None
        assert seg.start_time == 30.0

    def test_find_segment_out_of_bounds(self):
        """Test that out-of-bounds time returns None."""
        wps = [Waypoint(x=0.0, y=0.0), Waypoint(x=100.0, y=0.0)]
        timestamps = [10.0, 30.0]
        segments = create_segments_from_waypoints(wps, timestamps)

        assert find_segment_at_time(segments, 5.0) is None
        assert find_segment_at_time(segments, 35.0) is None


class TestTrajectoryInterpolation:
    """Tests for full trajectory interpolation."""

    def test_interpolate_position_at_time(self):
        """Test interpolating position at specific time."""
        wps = [
            Waypoint(x=0.0, y=0.0),
            Waypoint(x=100.0, y=0.0),
        ]
        timestamps = [0.0, 60.0]
        segments = create_segments_from_waypoints(wps, timestamps)

        pos = interpolate_position_at_time(segments, 30.0)
        assert pos is not None
        assert pos == (50.0, 0.0, 0.0)

    def test_interpolate_at_boundaries(self):
        """Test interpolation at segment boundaries."""
        wps = [
            Waypoint(x=0.0, y=0.0),
            Waypoint(x=100.0, y=0.0),
        ]
        timestamps = [0.0, 60.0]
        segments = create_segments_from_waypoints(wps, timestamps)

        assert interpolate_position_at_time(segments, 0.0) == (0.0, 0.0, 0.0)
        assert interpolate_position_at_time(segments, 60.0) == (100.0, 0.0, 0.0)

    def test_sample_trajectory(self):
        """Test sampling trajectory at regular intervals."""
        wps = [
            Waypoint(x=0.0, y=0.0),
            Waypoint(x=100.0, y=0.0),
        ]
        timestamps = [0.0, 100.0]
        segments = create_segments_from_waypoints(wps, timestamps)

        samples = sample_trajectory(segments, 0.0, 100.0, 20.0)

        assert len(samples) == 6  # 0, 20, 40, 60, 80, 100
        assert samples[0] == (0.0, (0.0, 0.0, 0.0))
        assert samples[-1] == (100.0, (100.0, 0.0, 0.0))

    def test_sample_trajectory_partial_window(self):
        """Test sampling within a subset of trajectory time."""
        wps = [
            Waypoint(x=0.0, y=0.0),
            Waypoint(x=100.0, y=0.0),
        ]
        timestamps = [0.0, 100.0]
        segments = create_segments_from_waypoints(wps, timestamps)

        samples = sample_trajectory(segments, 20.0, 80.0, 20.0)

        assert samples[0][0] == 20.0
        assert samples[-1][0] == 80.0
