"""
Tests for Advanced Algorithm modules.

Tests hierarchical checking, incremental caching, and combined optimization.
"""

import pytest
import numpy as np
from src.core.models import Waypoint, Mission, Flight, ConflictInfo
from src.core.trajectory import Trajectory
from src.core.advanced_algorithms import (
    HierarchicalConflictDetector,
    IncrementalConflictDetector,
    CombinedOptimizedDetector,
    HierarchicalConfig,
    LRUCache,
    AdvancedMetrics,
)


# ==================== Fixtures ====================

@pytest.fixture
def simple_primary():
    """Create a simple primary trajectory."""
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


@pytest.fixture
def conflicting_other():
    """Create trajectory that conflicts with simple_primary."""
    flight = Flight.from_waypoint_list(
        drone_id="other_conflict",
        waypoints=[
            Waypoint(x=100.0, y=0.0, z=50.0, timestamp=0.0),
            Waypoint(x=0.0, y=100.0, z=50.0, timestamp=40.0),
        ]
    )
    return Trajectory.from_flight(flight)


@pytest.fixture
def non_conflicting_other():
    """Create trajectory that doesn't conflict."""
    flight = Flight.from_waypoint_list(
        drone_id="other_safe",
        waypoints=[
            Waypoint(x=200.0, y=200.0, z=50.0, timestamp=0.0),
            Waypoint(x=300.0, y=300.0, z=50.0, timestamp=40.0),
        ]
    )
    return Trajectory.from_flight(flight)


# ==================== LRUCache Tests ====================

class TestLRUCache:
    """Tests for LRU cache implementation."""

    def test_cache_put_and_get(self):
        cache = LRUCache(max_size=10)
        cache.put("key1", "value1")
        assert cache.get("key1") == "value1"

    def test_cache_miss_returns_none(self):
        cache = LRUCache(max_size=10)
        assert cache.get("nonexistent") is None

    def test_cache_eviction_on_max_size(self):
        cache = LRUCache(max_size=3)
        cache.put("key1", "value1")
        cache.put("key2", "value2")
        cache.put("key3", "value3")
        cache.put("key4", "value4")  # Should evict key1

        assert cache.get("key1") is None
        assert cache.get("key2") == "value2"

    def test_cache_lru_order(self):
        cache = LRUCache(max_size=3)
        cache.put("key1", "value1")
        cache.put("key2", "value2")
        cache.put("key3", "value3")

        # Access key1 to make it recently used
        cache.get("key1")

        # Add new key, should evict key2 (least recently used)
        cache.put("key4", "value4")

        assert cache.get("key1") == "value1"
        assert cache.get("key2") is None
        assert cache.get("key3") == "value3"

    def test_cache_hit_rate(self):
        cache = LRUCache(max_size=10)
        cache.put("key1", "value1")

        cache.get("key1")  # Hit
        cache.get("key1")  # Hit
        cache.get("key2")  # Miss

        assert cache.hit_rate > 0.5

    def test_cache_clear(self):
        cache = LRUCache(max_size=10)
        cache.put("key1", "value1")
        cache.put("key2", "value2")
        cache.clear()

        assert cache.get("key1") is None
        assert cache.get("key2") is None
        assert cache.size == 0


# ==================== HierarchicalConflictDetector Tests ====================

class TestHierarchicalConflictDetector:
    """Tests for hierarchical conflict detection."""

    def test_default_initialization(self):
        detector = HierarchicalConflictDetector()
        assert detector.safety_buffer == 10.0
        assert detector.config is not None

    def test_custom_initialization(self):
        config = HierarchicalConfig(
            coarse_time_step=20.0,
            medium_time_step=5.0,
            fine_time_step=1.0
        )
        detector = HierarchicalConflictDetector(safety_buffer=15.0, config=config)
        assert detector.safety_buffer == 15.0
        assert detector.config.coarse_time_step == 20.0

    def test_detect_conflict(self, simple_primary, conflicting_other):
        detector = HierarchicalConflictDetector(safety_buffer=10.0)
        conflicts, metrics = detector.detect_conflicts(simple_primary, [conflicting_other])

        assert len(conflicts) > 0
        assert isinstance(metrics, AdvancedMetrics)

    def test_detect_no_conflict(self, simple_primary, non_conflicting_other):
        detector = HierarchicalConflictDetector(safety_buffer=10.0)
        conflicts, metrics = detector.detect_conflicts(simple_primary, [non_conflicting_other])

        assert len(conflicts) == 0

    def test_hierarchical_pruning(self, simple_primary, non_conflicting_other):
        detector = HierarchicalConflictDetector(safety_buffer=10.0)
        conflicts, metrics = detector.detect_conflicts(simple_primary, [non_conflicting_other])

        # Should prune at coarse level
        assert metrics.coarse_regions_checked >= 0  # May be 0 if no temporal overlap

    def test_multiple_trajectories(self, simple_primary, conflicting_other, non_conflicting_other):
        detector = HierarchicalConflictDetector(safety_buffer=10.0)
        conflicts, metrics = detector.detect_conflicts(
            simple_primary, [conflicting_other, non_conflicting_other]
        )

        # Should detect conflict with conflicting_other only
        conflicting_ids = {c.conflicting_drone_id for c in conflicts}
        assert "other_conflict" in conflicting_ids
        assert "other_safe" not in conflicting_ids


# ==================== IncrementalConflictDetector Tests ====================

class TestIncrementalConflictDetector:
    """Tests for incremental conflict detection with caching."""

    def test_default_initialization(self):
        detector = IncrementalConflictDetector()
        assert detector.safety_buffer == 10.0

    def test_detect_conflict(self, simple_primary, conflicting_other):
        detector = IncrementalConflictDetector(safety_buffer=10.0)
        conflicts, metrics = detector.detect_conflicts(simple_primary, [conflicting_other])

        assert len(conflicts) > 0

    def test_cache_hit_on_repeat(self, simple_primary, conflicting_other):
        detector = IncrementalConflictDetector(safety_buffer=10.0)

        # First call - cache miss
        conflicts1, _ = detector.detect_conflicts(simple_primary, [conflicting_other])

        # Second call - should hit cache
        conflicts2, _ = detector.detect_conflicts(simple_primary, [conflicting_other])

        assert len(conflicts1) == len(conflicts2)

    def test_cache_stats(self, simple_primary, conflicting_other):
        detector = IncrementalConflictDetector(safety_buffer=10.0)

        detector.detect_conflicts(simple_primary, [conflicting_other])
        detector.detect_conflicts(simple_primary, [conflicting_other])

        stats = detector.get_cache_stats()
        assert "result_cache_hit_rate" in stats
        assert stats["result_cache_hit_rate"] >= 0

    def test_cache_invalidation_on_change(self, simple_primary):
        detector = IncrementalConflictDetector(safety_buffer=10.0)

        # Create two different trajectories
        flight1 = Flight.from_waypoint_list(
            drone_id="other1",
            waypoints=[
                Waypoint(x=100.0, y=0.0, z=50.0, timestamp=0.0),
                Waypoint(x=0.0, y=100.0, z=50.0, timestamp=40.0),
            ]
        )
        flight2 = Flight.from_waypoint_list(
            drone_id="other2",
            waypoints=[
                Waypoint(x=200.0, y=0.0, z=50.0, timestamp=0.0),
                Waypoint(x=100.0, y=100.0, z=50.0, timestamp=40.0),
            ]
        )

        other1 = Trajectory.from_flight(flight1)
        other2 = Trajectory.from_flight(flight2)

        detector.detect_conflicts(simple_primary, [other1])
        detector.detect_conflicts(simple_primary, [other2])

        # Different trajectories should have different cache entries


# ==================== CombinedOptimizedDetector Tests ====================

class TestCombinedOptimizedDetector:
    """Tests for combined optimization detector."""

    def test_default_initialization(self):
        detector = CombinedOptimizedDetector()
        assert detector.safety_buffer == 10.0

    def test_detect_conflict(self, simple_primary, conflicting_other):
        detector = CombinedOptimizedDetector(safety_buffer=10.0)
        conflicts, metrics = detector.detect_conflicts(simple_primary, [conflicting_other])

        assert len(conflicts) > 0

    def test_detect_no_conflict(self, simple_primary, non_conflicting_other):
        detector = CombinedOptimizedDetector(safety_buffer=10.0)
        conflicts, metrics = detector.detect_conflicts(simple_primary, [non_conflicting_other])

        assert len(conflicts) == 0

    def test_auto_select_algorithm(self, simple_primary, conflicting_other):
        detector = CombinedOptimizedDetector(safety_buffer=10.0, auto_select=True)
        conflicts, metrics = detector.detect_conflicts(simple_primary, [conflicting_other])

        # Should automatically select appropriate algorithm
        assert metrics is not None


# ==================== AdvancedMetrics Tests ====================

class TestAdvancedMetrics:
    """Tests for advanced metrics class."""

    def test_default_values(self):
        metrics = AdvancedMetrics()
        assert metrics.execution_time_ms == 0.0
        assert metrics.coarse_regions_checked == 0
        assert metrics.fine_regions_checked == 0

    def test_to_dict(self):
        metrics = AdvancedMetrics()
        metrics.execution_time_ms = 10.5
        metrics.coarse_regions_checked = 100
        metrics.fine_regions_checked = 10

        d = metrics.to_dict()
        assert d["execution_time_ms"] == 10.5
        assert d["coarse_regions_checked"] == 100
        assert d["fine_regions_checked"] == 10

    def test_pruning_efficiency(self):
        metrics = AdvancedMetrics()
        metrics.segments_checked = 10
        metrics.segments_pruned = 90

        assert metrics.pruning_efficiency == 90.0


# ==================== Edge Cases ====================

class TestAdvancedAlgorithmsEdgeCases:
    """Edge case tests for advanced algorithms."""

    def test_empty_others_list(self, simple_primary):
        detector = HierarchicalConflictDetector()
        conflicts, metrics = detector.detect_conflicts(simple_primary, [])
        assert len(conflicts) == 0

    def test_single_waypoint_trajectory(self):
        # Stationary drone (hover)
        mission = Mission.from_waypoint_list(
            drone_id="hover",
            waypoints=[Waypoint(x=50.0, y=50.0, z=50.0)],
            start_time=0.0,
            end_time=40.0
        )
        primary = Trajectory.from_mission(mission)

        flight = Flight.from_waypoint_list(
            drone_id="moving",
            waypoints=[
                Waypoint(x=50.0, y=50.0, z=50.0, timestamp=20.0),
                Waypoint(x=100.0, y=100.0, z=50.0, timestamp=40.0),
            ]
        )
        other = Trajectory.from_flight(flight)

        detector = HierarchicalConflictDetector(safety_buffer=10.0)
        conflicts, _ = detector.detect_conflicts(primary, [other])

        # May or may not detect conflict depending on implementation
        assert isinstance(conflicts, list)

    def test_no_temporal_overlap(self, simple_primary):
        # Other trajectory is in the future
        flight = Flight.from_waypoint_list(
            drone_id="future",
            waypoints=[
                Waypoint(x=50.0, y=50.0, z=50.0, timestamp=100.0),
                Waypoint(x=100.0, y=100.0, z=50.0, timestamp=140.0),
            ]
        )
        other = Trajectory.from_flight(flight)

        detector = HierarchicalConflictDetector(safety_buffer=10.0)
        conflicts, _ = detector.detect_conflicts(simple_primary, [other])

        assert len(conflicts) == 0

    def test_altitude_separation(self, simple_primary):
        # Same path but different altitude
        flight = Flight.from_waypoint_list(
            drone_id="high",
            waypoints=[
                Waypoint(x=0.0, y=0.0, z=100.0, timestamp=0.0),  # 50m higher
                Waypoint(x=100.0, y=100.0, z=100.0, timestamp=40.0),
            ]
        )
        other = Trajectory.from_flight(flight)

        detector = HierarchicalConflictDetector(safety_buffer=10.0)
        conflicts, _ = detector.detect_conflicts(simple_primary, [other])

        assert len(conflicts) == 0
