"""
Conflict Detection Module for UAV Strategic Deconfliction.

This module implements advanced conflict detection algorithms that check
for spatial-temporal conflicts between drone trajectories.

Key features:
- CPA (Closest Point of Approach) optimization for 2-10x speedup
- Continuous trajectory sampling (not just waypoint-to-waypoint)
- Configurable safety buffer distance
- Configurable time resolution for sampling
- Conflict merging for adjacent time windows
- Detailed conflict information generation
- Performance metrics tracking
"""

from __future__ import annotations

import time
import math
from typing import List, Tuple, Optional
from dataclasses import dataclass, field

from .models import ConflictInfo, TimeWindow, PerformanceMetrics
from .trajectory import Trajectory, TrajectoryPair
from .interpolation import (
    calculate_distance_3d,
    midpoint,
    InterpolationSegment
)


# Small epsilon for floating point comparisons
EPSILON = 1e-9


@dataclass
class ConflictSample:
    """
    Represents a single sample point where a conflict was detected.

    Internal data structure used during conflict detection before merging.
    """
    time: float
    distance: float
    primary_position: Tuple[float, float, float]
    other_position: Tuple[float, float, float]

    @property
    def conflict_location(self) -> Tuple[float, float, float]:
        """Midpoint between the two drone positions."""
        return midpoint(self.primary_position, self.other_position)


@dataclass
class ConflictWindow:
    """
    Represents a merged window of conflict samples.

    Groups consecutive conflict samples into a single window with
    aggregated information.
    """
    drone_id: str
    samples: List[ConflictSample] = field(default_factory=list)

    @property
    def start_time(self) -> float:
        """Start time of the conflict window."""
        if not self.samples:
            return 0.0
        return min(s.time for s in self.samples)

    @property
    def end_time(self) -> float:
        """End time of the conflict window."""
        if not self.samples:
            return 0.0
        return max(s.time for s in self.samples)

    @property
    def duration(self) -> float:
        """Duration of the conflict window."""
        return self.end_time - self.start_time

    @property
    def min_distance(self) -> float:
        """Minimum separation distance observed in this window."""
        if not self.samples:
            return float('inf')
        return min(s.distance for s in self.samples)

    @property
    def min_distance_sample(self) -> Optional[ConflictSample]:
        """The sample with the minimum separation distance."""
        if not self.samples:
            return None
        return min(self.samples, key=lambda s: s.distance)

    def to_conflict_info(self) -> ConflictInfo:
        """Convert to ConflictInfo for external API."""
        min_sample = self.min_distance_sample
        if min_sample is None:
            raise ValueError("Cannot convert empty ConflictWindow to ConflictInfo")

        return ConflictInfo(
            conflicting_drone_id=self.drone_id,
            conflict_location=min_sample.conflict_location,
            conflict_time_start=self.start_time,
            conflict_time_end=self.end_time,
            min_separation_distance=self.min_distance,
            primary_position=min_sample.primary_position,
            other_position=min_sample.other_position
        )


@dataclass
class CPAResult:
    """
    Result of Closest Point of Approach calculation between two segments.

    The CPA is the point in time where two moving objects are closest.
    This is used to quickly determine if detailed sampling is needed.
    """
    min_distance: float
    time_of_closest: float
    primary_position: Tuple[float, float, float]
    other_position: Tuple[float, float, float]
    is_valid: bool = True


class ConflictDetector:
    """
    Detects spatial-temporal conflicts between drone trajectories.

    The detector uses a two-phase approach:
    1. CPA Analysis: Analytically compute the closest approach for each segment pair
    2. Detailed Sampling: Only sample segments where CPA < safety_buffer

    This CPA-based optimization typically provides 2-10x speedup for sparse airspace.

    Attributes:
        safety_buffer: Minimum required separation distance in meters
        time_resolution: Time step for trajectory sampling in seconds
        use_cpa_optimization: Enable CPA-based segment pruning
    """

    def __init__(
        self,
        safety_buffer: float = 10.0,
        time_resolution: float = 0.1,
        use_cpa_optimization: bool = True
    ):
        """
        Initialize the conflict detector.

        Args:
            safety_buffer: Minimum separation distance in meters (default: 10.0)
            time_resolution: Sampling interval in seconds (default: 0.1)
            use_cpa_optimization: Enable CPA optimization (default: True)
        """
        if safety_buffer <= 0:
            raise ValueError("safety_buffer must be positive")
        if time_resolution <= 0:
            raise ValueError("time_resolution must be positive")

        self.safety_buffer = safety_buffer
        self.time_resolution = time_resolution
        self.use_cpa_optimization = use_cpa_optimization

        # Performance tracking
        self._metrics = PerformanceMetrics()

    def detect_conflicts(
        self,
        primary: Trajectory,
        others: List[Trajectory]
    ) -> Tuple[List[ConflictInfo], PerformanceMetrics]:
        """
        Detect all conflicts between a primary trajectory and other trajectories.

        Args:
            primary: The primary drone trajectory to check
            others: List of other drone trajectories

        Returns:
            Tuple of (List of ConflictInfo objects, PerformanceMetrics)
        """
        start_time = time.perf_counter()

        # Reset metrics
        self._metrics = PerformanceMetrics()

        all_conflicts: List[ConflictInfo] = []

        for other in others:
            conflicts = self._detect_conflicts_between_pair(primary, other)
            all_conflicts.extend(conflicts)

        # Sort by conflict start time for deterministic ordering
        all_conflicts.sort(key=lambda c: (c.conflict_time_start, c.conflicting_drone_id))

        # Record execution time
        self._metrics.execution_time_ms = (time.perf_counter() - start_time) * 1000

        return all_conflicts, self._metrics

    def _detect_conflicts_between_pair(
        self,
        primary: Trajectory,
        other: Trajectory
    ) -> List[ConflictInfo]:
        """
        Detect conflicts between two trajectories using CPA optimization.

        Args:
            primary: Primary trajectory
            other: Other trajectory

        Returns:
            List of ConflictInfo objects
        """
        pair = TrajectoryPair(primary=primary, other=other)

        # Check for temporal overlap first (optimization)
        overlap = pair.temporal_overlap
        if overlap is None:
            self._metrics.early_terminations += 1
            return []

        # Use CPA optimization if enabled
        if self.use_cpa_optimization:
            conflict_samples = self._detect_with_cpa(primary, other, overlap)
        else:
            conflict_samples = self._sample_and_detect(pair, overlap)

        if not conflict_samples:
            return []

        # Merge consecutive samples into conflict windows
        windows = self._merge_conflict_samples(conflict_samples, other.drone_id)

        # Convert to ConflictInfo
        return [w.to_conflict_info() for w in windows]

    def _detect_with_cpa(
        self,
        primary: Trajectory,
        other: Trajectory,
        overlap: TimeWindow
    ) -> List[ConflictSample]:
        """
        Detect conflicts using CPA-based segment pruning.

        For each pair of overlapping segments, compute the analytical CPA.
        Only perform detailed sampling if CPA < safety_buffer.

        Args:
            primary: Primary trajectory
            other: Other trajectory
            overlap: Time window to check

        Returns:
            List of ConflictSample objects
        """
        samples: List[ConflictSample] = []

        # Get segments from both trajectories
        primary_segments = primary.segments
        other_segments = other.segments

        for p_seg in primary_segments:
            for o_seg in other_segments:
                # Check temporal overlap between segments
                seg_overlap = self._segment_temporal_overlap(p_seg, o_seg, overlap)
                if seg_overlap is None:
                    continue

                self._metrics.cpa_calculations += 1

                # Compute CPA for this segment pair
                cpa = self._compute_segment_cpa(p_seg, o_seg, seg_overlap)

                if not cpa.is_valid:
                    # Fallback to sampling if CPA calculation failed
                    self._metrics.segments_checked += 1
                    seg_samples = self._sample_segment_pair(
                        p_seg, o_seg, seg_overlap
                    )
                    samples.extend(seg_samples)
                elif cpa.min_distance < self.safety_buffer:
                    # CPA within buffer - need detailed sampling
                    self._metrics.segments_checked += 1
                    seg_samples = self._sample_segment_pair(
                        p_seg, o_seg, seg_overlap
                    )
                    samples.extend(seg_samples)
                else:
                    # CPA outside buffer - prune this segment pair
                    self._metrics.segments_pruned += 1

        return samples

    def _segment_temporal_overlap(
        self,
        seg1: InterpolationSegment,
        seg2: InterpolationSegment,
        constraint: TimeWindow
    ) -> Optional[TimeWindow]:
        """
        Calculate temporal overlap between two segments within a constraint window.
        """
        start = max(seg1.start_time, seg2.start_time, constraint.start)
        end = min(seg1.end_time, seg2.end_time, constraint.end)

        if start >= end:
            return None
        return TimeWindow(start, end)

    def _compute_segment_cpa(
        self,
        seg1: InterpolationSegment,
        seg2: InterpolationSegment,
        overlap: TimeWindow
    ) -> CPAResult:
        """
        Compute Closest Point of Approach between two trajectory segments.

        Uses parametric representation of the line segments to find the time
        at which the distance is minimized.

        Mathematical approach:
        - Each segment is parameterized as P(t) = P0 + v * t where v is velocity
        - Distance squared D²(t) = |P1(t) - P2(t)|²
        - Minimize by setting dD²/dt = 0 and solving for t

        Args:
            seg1: First trajectory segment
            seg2: Second trajectory segment
            overlap: Time window for CPA calculation

        Returns:
            CPAResult with minimum distance and time
        """
        # Extract segment parameters
        # Segment 1: from p1_start at t1_start to p1_end at t1_end
        p1_start = seg1.start_waypoint.to_tuple()
        p1_end = seg1.end_waypoint.to_tuple()
        t1_start = seg1.start_time
        t1_dur = seg1.duration

        # Segment 2: from p2_start at t2_start to p2_end at t2_end
        p2_start = seg2.start_waypoint.to_tuple()
        p2_end = seg2.end_waypoint.to_tuple()
        t2_start = seg2.start_time
        t2_dur = seg2.duration

        # Compute velocities (units per second)
        if t1_dur > EPSILON:
            v1 = tuple((p1_end[i] - p1_start[i]) / t1_dur for i in range(3))
        else:
            v1 = (0.0, 0.0, 0.0)

        if t2_dur > EPSILON:
            v2 = tuple((p2_end[i] - p2_start[i]) / t2_dur for i in range(3))
        else:
            v2 = (0.0, 0.0, 0.0)

        # Relative velocity
        dv = tuple(v1[i] - v2[i] for i in range(3))

        # Position of drone 1 at time t: p1(t) = p1_start + v1 * (t - t1_start)
        # Position of drone 2 at time t: p2(t) = p2_start + v2 * (t - t2_start)
        # Relative position at t=0 reference:
        # dr(t) = p1(t) - p2(t)

        # At overlap.start, compute initial relative position
        t_ref = overlap.start
        p1_at_ref = tuple(
            p1_start[i] + v1[i] * (t_ref - t1_start) for i in range(3)
        )
        p2_at_ref = tuple(
            p2_start[i] + v2[i] * (t_ref - t2_start) for i in range(3)
        )
        dp0 = tuple(p1_at_ref[i] - p2_at_ref[i] for i in range(3))

        # D²(τ) = |dp0 + dv * τ|² where τ = t - t_ref
        # D²(τ) = |dp0|² + 2*(dp0 · dv)*τ + |dv|²*τ²
        # dD²/dτ = 2*(dp0 · dv) + 2*|dv|²*τ = 0
        # τ_min = -(dp0 · dv) / |dv|²

        dv_dot_dv = sum(dv[i] ** 2 for i in range(3))
        dp0_dot_dv = sum(dp0[i] * dv[i] for i in range(3))

        if dv_dot_dv < EPSILON:
            # Parallel or stationary - distance is constant
            # Use midpoint of overlap
            t_cpa = (overlap.start + overlap.end) / 2
        else:
            tau_min = -dp0_dot_dv / dv_dot_dv
            t_cpa = t_ref + tau_min

        # Clamp to overlap window
        t_cpa = max(overlap.start, min(overlap.end, t_cpa))

        # Compute positions at CPA time
        p1_cpa = tuple(
            p1_start[i] + v1[i] * (t_cpa - t1_start) for i in range(3)
        )
        p2_cpa = tuple(
            p2_start[i] + v2[i] * (t_cpa - t2_start) for i in range(3)
        )

        min_distance = calculate_distance_3d(p1_cpa, p2_cpa)

        # Also check endpoints of the overlap window (in case minimum is at boundary)
        for t_check in [overlap.start, overlap.end]:
            p1_t = tuple(
                p1_start[i] + v1[i] * (t_check - t1_start) for i in range(3)
            )
            p2_t = tuple(
                p2_start[i] + v2[i] * (t_check - t2_start) for i in range(3)
            )
            d = calculate_distance_3d(p1_t, p2_t)
            if d < min_distance:
                min_distance = d
                t_cpa = t_check
                p1_cpa = p1_t
                p2_cpa = p2_t

        return CPAResult(
            min_distance=min_distance,
            time_of_closest=t_cpa,
            primary_position=p1_cpa,
            other_position=p2_cpa,
            is_valid=True
        )

    def _sample_segment_pair(
        self,
        seg1: InterpolationSegment,
        seg2: InterpolationSegment,
        overlap: TimeWindow
    ) -> List[ConflictSample]:
        """
        Sample a pair of segments at regular intervals to find conflicts.
        """
        samples: List[ConflictSample] = []
        t = overlap.start

        while t <= overlap.end:
            self._metrics.time_samples_checked += 1

            # Interpolate positions
            if seg1.duration > EPSILON:
                local_t1 = (t - seg1.start_time) / seg1.duration
                local_t1 = max(0.0, min(1.0, local_t1))
            else:
                local_t1 = 0.0

            if seg2.duration > EPSILON:
                local_t2 = (t - seg2.start_time) / seg2.duration
                local_t2 = max(0.0, min(1.0, local_t2))
            else:
                local_t2 = 0.0

            p1 = self._interpolate_segment(seg1, local_t1)
            p2 = self._interpolate_segment(seg2, local_t2)

            distance = calculate_distance_3d(p1, p2)

            if distance < self.safety_buffer:
                samples.append(ConflictSample(
                    time=t,
                    distance=distance,
                    primary_position=p1,
                    other_position=p2
                ))

            t += self.time_resolution

        return samples

    def _interpolate_segment(
        self,
        seg: InterpolationSegment,
        local_t: float
    ) -> Tuple[float, float, float]:
        """Interpolate position within a segment."""
        start = seg.start_waypoint.to_tuple()
        end = seg.end_waypoint.to_tuple()
        return tuple(
            start[i] + local_t * (end[i] - start[i]) for i in range(3)
        )

    def _sample_and_detect(
        self,
        pair: TrajectoryPair,
        overlap: TimeWindow
    ) -> List[ConflictSample]:
        """
        Sample trajectories and detect conflict points (non-optimized path).

        Args:
            pair: Trajectory pair to check
            overlap: Time window to sample within

        Returns:
            List of ConflictSample objects where conflicts detected
        """
        samples: List[ConflictSample] = []
        t = overlap.start

        while t <= overlap.end:
            self._metrics.time_samples_checked += 1
            positions = pair.get_positions_at_time(t)

            if positions is not None:
                primary_pos, other_pos = positions
                distance = calculate_distance_3d(primary_pos, other_pos)

                if distance < self.safety_buffer:
                    samples.append(ConflictSample(
                        time=t,
                        distance=distance,
                        primary_position=primary_pos,
                        other_position=other_pos
                    ))

            t += self.time_resolution

        # Check endpoint if we didn't land exactly on it
        if t - self.time_resolution < overlap.end:
            t = overlap.end
            positions = pair.get_positions_at_time(t)

            if positions is not None:
                primary_pos, other_pos = positions
                distance = calculate_distance_3d(primary_pos, other_pos)

                if distance < self.safety_buffer:
                    # Check if we already have a very close sample
                    if not samples or abs(samples[-1].time - t) > EPSILON:
                        samples.append(ConflictSample(
                            time=t,
                            distance=distance,
                            primary_position=primary_pos,
                            other_position=other_pos
                        ))

        return samples

    def _merge_conflict_samples(
        self,
        samples: List[ConflictSample],
        drone_id: str
    ) -> List[ConflictWindow]:
        """
        Merge consecutive conflict samples into conflict windows.

        Samples within 2 * time_resolution of each other are merged into
        a single window.

        Args:
            samples: List of conflict samples (assumed sorted by time)
            drone_id: ID of the conflicting drone

        Returns:
            List of merged ConflictWindow objects
        """
        if not samples:
            return []

        # Sort samples by time
        sorted_samples = sorted(samples, key=lambda s: s.time)

        windows: List[ConflictWindow] = []
        current_window = ConflictWindow(drone_id=drone_id)
        current_window.samples.append(sorted_samples[0])

        merge_threshold = 2.0 * self.time_resolution

        for i in range(1, len(sorted_samples)):
            sample = sorted_samples[i]
            prev_sample = sorted_samples[i - 1]

            # If this sample is close enough to previous, add to current window
            if sample.time - prev_sample.time <= merge_threshold:
                current_window.samples.append(sample)
            else:
                # Start new window
                windows.append(current_window)
                current_window = ConflictWindow(drone_id=drone_id)
                current_window.samples.append(sample)

        # Don't forget the last window
        if current_window.samples:
            windows.append(current_window)

        return windows

    def check_instant_conflict(
        self,
        primary: Trajectory,
        other: Trajectory,
        t: float
    ) -> Optional[ConflictSample]:
        """
        Check for conflict at a specific instant in time.

        Args:
            primary: Primary trajectory
            other: Other trajectory
            t: Time to check

        Returns:
            ConflictSample if conflict detected, None otherwise
        """
        pair = TrajectoryPair(primary=primary, other=other)
        positions = pair.get_positions_at_time(t)

        if positions is None:
            return None

        primary_pos, other_pos = positions
        distance = calculate_distance_3d(primary_pos, other_pos)

        if distance < self.safety_buffer:
            return ConflictSample(
                time=t,
                distance=distance,
                primary_position=primary_pos,
                other_position=other_pos
            )

        return None

    def find_minimum_separation(
        self,
        primary: Trajectory,
        other: Trajectory
    ) -> Tuple[Optional[float], Optional[float]]:
        """
        Find the minimum separation distance between two trajectories.

        Args:
            primary: Primary trajectory
            other: Other trajectory

        Returns:
            Tuple of (min_distance, time_of_min_distance), or (None, None) if
            trajectories don't overlap temporally
        """
        pair = TrajectoryPair(primary=primary, other=other)
        overlap = pair.temporal_overlap

        if overlap is None:
            return (None, None)

        min_distance = float('inf')
        min_time = None

        t = overlap.start
        while t <= overlap.end:
            positions = pair.get_positions_at_time(t)

            if positions is not None:
                distance = calculate_distance_3d(positions[0], positions[1])
                if distance < min_distance:
                    min_distance = distance
                    min_time = t

            t += self.time_resolution

        # Check endpoint
        if t - self.time_resolution < overlap.end:
            positions = pair.get_positions_at_time(overlap.end)
            if positions is not None:
                distance = calculate_distance_3d(positions[0], positions[1])
                if distance < min_distance:
                    min_distance = distance
                    min_time = overlap.end

        if min_time is None:
            return (None, None)

        return (min_distance, min_time)


def detect_all_conflicts(
    primary: Trajectory,
    others: List[Trajectory],
    safety_buffer: float = 10.0,
    time_resolution: float = 0.1,
    use_cpa_optimization: bool = True
) -> Tuple[List[ConflictInfo], PerformanceMetrics]:
    """
    Convenience function to detect conflicts without instantiating ConflictDetector.

    Args:
        primary: Primary trajectory
        others: List of other trajectories
        safety_buffer: Minimum separation distance in meters
        time_resolution: Sampling interval in seconds
        use_cpa_optimization: Enable CPA-based pruning

    Returns:
        Tuple of (List of ConflictInfo objects, PerformanceMetrics)
    """
    detector = ConflictDetector(
        safety_buffer=safety_buffer,
        time_resolution=time_resolution,
        use_cpa_optimization=use_cpa_optimization
    )
    return detector.detect_conflicts(primary, others)


def check_trajectories_conflict(
    primary: Trajectory,
    other: Trajectory,
    safety_buffer: float = 10.0,
    time_resolution: float = 0.1
) -> bool:
    """
    Quick check if two trajectories have any conflict.

    Args:
        primary: Primary trajectory
        other: Other trajectory
        safety_buffer: Minimum separation distance
        time_resolution: Sampling interval

    Returns:
        True if any conflict detected, False otherwise
    """
    conflicts, _ = detect_all_conflicts(
        primary,
        [other],
        safety_buffer=safety_buffer,
        time_resolution=time_resolution
    )
    return len(conflicts) > 0
