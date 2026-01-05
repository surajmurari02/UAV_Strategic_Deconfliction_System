"""
Tests for Predictive Pruner module.

Tests CPA (Closest Point of Approach) analysis and trajectory pruning.
"""

import pytest
import numpy as np
from src.core.models import Waypoint, Mission, Flight
from src.core.trajectory import Trajectory
from src.core.predictive_pruner import (
    PredictivePruner,
    CPAResult,
    PruningDecision,
    prune_trajectories,
)


# ==================== Fixtures ====================

@pytest.fixture
def pruner():
    return PredictivePruner(safety_buffer=10.0)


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
def head_on_trajectory():
    """Trajectory on collision course."""
    flight = Flight.from_waypoint_list(
        drone_id="head_on",
        waypoints=[
            Waypoint(x=100.0, y=0.0, z=50.0, timestamp=0.0),
            Waypoint(x=0.0, y=0.0, z=50.0, timestamp=40.0),
        ]
    )
    return Trajectory.from_flight(flight)


@pytest.fixture
def parallel_trajectory():
    """Trajectory moving parallel but offset."""
    flight = Flight.from_waypoint_list(
        drone_id="parallel",
        waypoints=[
            Waypoint(x=0.0, y=50.0, z=50.0, timestamp=0.0),
            Waypoint(x=100.0, y=50.0, z=50.0, timestamp=40.0),
        ]
    )
    return Trajectory.from_flight(flight)


@pytest.fixture
def distant_trajectory():
    """Trajectory far from primary."""
    flight = Flight.from_waypoint_list(
        drone_id="distant",
        waypoints=[
            Waypoint(x=500.0, y=500.0, z=50.0, timestamp=0.0),
            Waypoint(x=600.0, y=600.0, z=50.0, timestamp=40.0),
        ]
    )
    return Trajectory.from_flight(flight)


# ==================== CPA Computation Tests ====================

class TestCPAComputation:
    """Tests for CPA calculation."""

    def test_head_on_collision_cpa(self, pruner):
        """Two objects moving directly toward each other."""
        p0 = np.array([0.0, 0.0, 0.0])
        v_p = np.array([1.0, 0.0, 0.0])  # Moving right
        q0 = np.array([10.0, 0.0, 0.0])
        v_q = np.array([-1.0, 0.0, 0.0])  # Moving left

        result = pruner.compute_cpa(p0, v_p, q0, v_q, 0.0, 10.0)

        # CPA should occur at meeting point
        assert result.min_distance < 0.1  # Nearly zero
        assert 4.0 < result.time_of_cpa < 6.0  # Meet around t=5

    def test_parallel_motion_cpa(self, pruner):
        """Two objects moving in parallel."""
        p0 = np.array([0.0, 0.0, 0.0])
        v_p = np.array([1.0, 0.0, 0.0])
        q0 = np.array([0.0, 20.0, 0.0])  # Offset by 20
        v_q = np.array([1.0, 0.0, 0.0])  # Same velocity

        result = pruner.compute_cpa(p0, v_p, q0, v_q, 0.0, 10.0)

        # Distance should remain constant at 20
        assert abs(result.min_distance - 20.0) < 0.1

    def test_stationary_objects_cpa(self, pruner):
        """Two stationary objects."""
        p0 = np.array([0.0, 0.0, 0.0])
        v_p = np.array([0.0, 0.0, 0.0])
        q0 = np.array([15.0, 0.0, 0.0])
        v_q = np.array([0.0, 0.0, 0.0])

        result = pruner.compute_cpa(p0, v_p, q0, v_q, 0.0, 10.0)

        assert abs(result.min_distance - 15.0) < 0.1

    def test_crossing_trajectories_cpa(self, pruner):
        """Two trajectories that cross."""
        p0 = np.array([0.0, 0.0, 0.0])
        v_p = np.array([1.0, 1.0, 0.0])  # Diagonal
        q0 = np.array([10.0, 0.0, 0.0])
        v_q = np.array([-1.0, 1.0, 0.0])  # Opposite diagonal

        result = pruner.compute_cpa(p0, v_p, q0, v_q, 0.0, 10.0)

        # Should meet near the crossing point
        assert result.min_distance < 1.0

    def test_cpa_at_segment_boundary(self, pruner):
        """CPA would occur outside segment bounds."""
        p0 = np.array([0.0, 0.0, 0.0])
        v_p = np.array([1.0, 0.0, 0.0])
        q0 = np.array([100.0, 5.0, 0.0])
        v_q = np.array([-1.0, 0.0, 0.0])

        # Short segment - CPA happens after segment ends
        result = pruner.compute_cpa(p0, v_p, q0, v_q, 0.0, 2.0)

        # CPA should be clamped to segment end
        assert result.time_of_cpa <= 2.0


# ==================== Pruning Decision Tests ====================

class TestPruningDecisions:
    """Tests for pruning decision logic."""

    def test_prune_distant_trajectory(self, pruner, simple_primary, distant_trajectory):
        decision, results = pruner.analyze_trajectory_pair(simple_primary, distant_trajectory)
        assert decision == PruningDecision.PRUNE

    def test_check_required_for_close(self, pruner, simple_primary, head_on_trajectory):
        decision, results = pruner.analyze_trajectory_pair(simple_primary, head_on_trajectory)
        assert decision in [PruningDecision.CHECK_REQUIRED, PruningDecision.CONFLICT_LIKELY]

    def test_check_required_for_parallel_near(self, simple_primary):
        pruner = PredictivePruner(safety_buffer=100.0)  # Large buffer

        flight = Flight.from_waypoint_list(
            drone_id="near_parallel",
            waypoints=[
                Waypoint(x=0.0, y=50.0, z=50.0, timestamp=0.0),
                Waypoint(x=100.0, y=50.0, z=50.0, timestamp=40.0),
            ]
        )
        near = Trajectory.from_flight(flight)

        decision, results = pruner.analyze_trajectory_pair(simple_primary, near)
        assert decision == PruningDecision.CHECK_REQUIRED


# ==================== Filter Candidates Tests ====================

class TestFilterCandidates:
    """Tests for candidate filtering."""

    def test_filter_removes_distant(self, pruner, simple_primary, distant_trajectory, head_on_trajectory):
        candidates = pruner.filter_candidates(simple_primary, [distant_trajectory, head_on_trajectory])

        drone_ids = [c.drone_id for c in candidates]
        assert "distant" not in drone_ids
        assert "head_on" in drone_ids

    def test_filter_empty_list(self, pruner, simple_primary):
        candidates = pruner.filter_candidates(simple_primary, [])
        assert len(candidates) == 0

    def test_filter_all_distant(self, pruner, simple_primary, distant_trajectory):
        candidates = pruner.filter_candidates(simple_primary, [distant_trajectory])
        assert len(candidates) == 0

    def test_filter_all_close(self, pruner, simple_primary, head_on_trajectory):
        candidates = pruner.filter_candidates(simple_primary, [head_on_trajectory])
        assert len(candidates) == 1


# ==================== Stats Tests ====================

class TestPruningStats:
    """Tests for pruning statistics."""

    def test_stats_accumulate(self, pruner, simple_primary, distant_trajectory, head_on_trajectory):
        pruner.analyze_trajectory_pair(simple_primary, distant_trajectory)
        pruner.analyze_trajectory_pair(simple_primary, head_on_trajectory)

        stats = pruner.get_stats()
        assert stats["total_analyzed"] == 2
        assert stats["pruned"] >= 1  # distant should be pruned

    def test_stats_structure(self, pruner, simple_primary, distant_trajectory):
        pruner.analyze_trajectory_pair(simple_primary, distant_trajectory)
        stats = pruner.get_stats()

        assert "total_analyzed" in stats
        assert "pruned" in stats
        assert "candidates" in stats
        assert "pruning_rate" in stats


# ==================== Convenience Function Tests ====================

class TestConvenienceFunctions:
    """Tests for convenience functions."""

    def test_prune_trajectories_function(self, simple_primary, head_on_trajectory, distant_trajectory):
        candidates, stats = prune_trajectories(
            simple_primary,
            [head_on_trajectory, distant_trajectory],
            safety_buffer=10.0
        )

        assert len(candidates) == 1
        assert isinstance(stats, dict)


# ==================== Edge Cases ====================

class TestPrunerEdgeCases:
    """Edge case tests."""

    def test_identical_trajectories(self, simple_primary):
        # Same trajectory should not be pruned
        pruner = PredictivePruner(safety_buffer=10.0)
        decision, _ = pruner.analyze_trajectory_pair(simple_primary, simple_primary)

        assert decision != PruningDecision.PRUNE

    def test_no_temporal_overlap(self, simple_primary):
        # Future trajectory
        flight = Flight.from_waypoint_list(
            drone_id="future",
            waypoints=[
                Waypoint(x=0.0, y=0.0, z=50.0, timestamp=100.0),
                Waypoint(x=100.0, y=0.0, z=50.0, timestamp=140.0),
            ]
        )
        future = Trajectory.from_flight(flight)

        pruner = PredictivePruner(safety_buffer=10.0)
        decision, _ = pruner.analyze_trajectory_pair(simple_primary, future)

        assert decision == PruningDecision.PRUNE

    def test_invalid_safety_buffer(self):
        with pytest.raises(ValueError):
            PredictivePruner(safety_buffer=-5.0)

        with pytest.raises(ValueError):
            PredictivePruner(safety_buffer=0.0)
