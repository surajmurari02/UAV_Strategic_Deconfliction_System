"""
Temporal Checking Module for UAV Strategic Deconfliction.

Provides temporal analysis for trajectory conflicts:
- Time window overlap detection
- Temporal separation verification
- Conflict window management
"""

from __future__ import annotations

import numpy as np
from typing import List, Tuple, Optional, Dict, Any
from dataclasses import dataclass

from .trajectory import Trajectory
from .models import TimeWindow, ConflictInfo


@dataclass
class TemporalConflictWindow:
    """A temporal window where conflict occurs."""
    start_time: float
    end_time: float
    drone_id: str
    min_distance: float = float('inf')
    min_distance_time: float = 0.0

    @property
    def duration(self) -> float:
        return self.end_time - self.start_time

    def overlaps_with(self, other: 'TemporalConflictWindow') -> bool:
        """Check if this window overlaps with another."""
        return not (self.end_time < other.start_time or self.start_time > other.end_time)


class TemporalChecker:
    """
    Temporal analysis for trajectory conflict detection.

    Handles time-based aspects of deconfliction:
    - Determining if trajectories overlap in time
    - Finding the temporal intersection
    - Managing conflict time windows
    """

    TIME_EPSILON = 1e-9
    DEFAULT_MERGE_GAP = 0.5

    def __init__(self, merge_gap: float = DEFAULT_MERGE_GAP):
        self.merge_gap = merge_gap

    def check_overlap(self, window_a: TimeWindow, window_b: TimeWindow) -> Tuple[bool, float, float]:
        """Check if two time windows overlap. Returns (has_overlap, start, end)."""
        overlap_start = max(window_a.start, window_b.start)
        overlap_end = min(window_a.end, window_b.end)
        has_overlap = overlap_start < overlap_end - self.TIME_EPSILON
        return has_overlap, overlap_start, overlap_end

    def check_trajectory_overlap(self, primary: Trajectory, other: Trajectory) -> Tuple[bool, float, float]:
        """Check if two trajectories overlap in time."""
        window_a = TimeWindow(primary.start_time, primary.end_time)
        window_b = TimeWindow(other.start_time, other.end_time)
        return self.check_overlap(window_a, window_b)

    def get_overlap_window(self, primary: Trajectory, other: Trajectory) -> Optional[TimeWindow]:
        """Get the overlapping time window between trajectories."""
        has_overlap, start, end = self.check_trajectory_overlap(primary, other)
        return TimeWindow(start, end) if has_overlap else None

    def create_conflict_windows(
        self, conflict_samples: List[Tuple[float, float, str]], drone_id: str
    ) -> List[TemporalConflictWindow]:
        """Create conflict windows from individual conflict samples."""
        if not conflict_samples:
            return []

        # Filter and sort samples for this drone
        drone_samples = sorted(
            [(t, d) for t, d, did in conflict_samples if did == drone_id],
            key=lambda x: x[0]
        )
        if not drone_samples:
            return []

        windows = []
        current = None

        for t, dist in drone_samples:
            if current is None:
                current = TemporalConflictWindow(t, t, drone_id, dist, t)
            elif t - current.end_time <= self.merge_gap:
                current.end_time = t
                if dist < current.min_distance:
                    current.min_distance = dist
                    current.min_distance_time = t
            else:
                windows.append(current)
                current = TemporalConflictWindow(t, t, drone_id, dist, t)

        if current:
            windows.append(current)
        return windows

    def merge_conflict_windows(
        self, windows: List[TemporalConflictWindow]
    ) -> List[TemporalConflictWindow]:
        """Merge overlapping conflict windows."""
        if not windows:
            return []

        sorted_windows = sorted(windows, key=lambda w: w.start_time)
        merged = [sorted_windows[0]]

        for window in sorted_windows[1:]:
            last = merged[-1]
            if last.drone_id == window.drone_id and window.start_time <= last.end_time + self.merge_gap:
                # Merge: extend end time and track min distance
                last.end_time = max(last.end_time, window.end_time)
                if window.min_distance < last.min_distance:
                    last.min_distance = window.min_distance
                    last.min_distance_time = window.min_distance_time
            else:
                merged.append(window)

        return merged

    def find_temporal_gaps(
        self, windows: List[TemporalConflictWindow], total_window: TimeWindow
    ) -> List[TimeWindow]:
        """Find gaps (safe periods) between conflict windows."""
        if not windows:
            return [total_window]

        sorted_windows = sorted(windows, key=lambda w: w.start_time)
        gaps = []

        if sorted_windows[0].start_time > total_window.start:
            gaps.append(TimeWindow(total_window.start, sorted_windows[0].start_time))

        for i in range(len(sorted_windows) - 1):
            gap_start = sorted_windows[i].end_time
            gap_end = sorted_windows[i + 1].start_time
            if gap_end > gap_start:
                gaps.append(TimeWindow(gap_start, gap_end))

        if sorted_windows[-1].end_time < total_window.end:
            gaps.append(TimeWindow(sorted_windows[-1].end_time, total_window.end))

        return gaps

    def analyze_conflict_timing(self, conflicts: List[ConflictInfo]) -> Dict[str, Any]:
        """Analyze timing patterns in conflicts."""
        if not conflicts:
            return {"has_conflicts": False}

        start_times = [c.conflict_time_start for c in conflicts]
        end_times = [c.conflict_time_end for c in conflicts]
        durations = [e - s for s, e in zip(start_times, end_times)]

        return {
            "has_conflicts": True,
            "conflict_count": len(conflicts),
            "earliest_conflict": min(start_times),
            "latest_conflict_end": max(end_times),
            "total_conflict_time": sum(durations),
            "avg_conflict_duration": sum(durations) / len(durations),
        }


def check_temporal_overlap(primary: Trajectory, other: Trajectory) -> Optional[TimeWindow]:
    """Convenience function to check temporal overlap."""
    checker = TemporalChecker()
    return checker.get_overlap_window(primary, other)


def has_temporal_overlap(primary: Trajectory, other: Trajectory) -> bool:
    """Quick check for temporal overlap."""
    p_start, p_end = primary.start_time, primary.end_time
    o_start, o_end = other.start_time, other.end_time
    return not (p_end < o_start or p_start > o_end)
