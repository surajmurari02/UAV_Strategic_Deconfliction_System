"""
Spatial Checking Module for UAV Strategic Deconfliction.

Provides spatial analysis for trajectory conflicts:
- 3D distance calculations
- Bounding box intersection tests
- Altitude separation verification
"""

from __future__ import annotations

import numpy as np
from typing import List, Tuple, Optional
from dataclasses import dataclass

from .trajectory import Trajectory
from .models import ConflictInfo


@dataclass
class BoundingBox3D:
    """3D axis-aligned bounding box."""
    x_min: float
    x_max: float
    y_min: float
    y_max: float
    z_min: float
    z_max: float

    @classmethod
    def from_trajectory(cls, trajectory: Trajectory, samples: int = 50) -> 'BoundingBox3D':
        """Create bounding box from trajectory samples."""
        times = np.linspace(trajectory.start_time, trajectory.end_time, samples)
        points = [trajectory.get_position_at_time(t) for t in times]
        points = [p for p in points if p is not None]

        if not points:
            return cls(0, 0, 0, 0, 0, 0)

        arr = np.array(points)
        return cls(
            x_min=float(arr[:, 0].min()), x_max=float(arr[:, 0].max()),
            y_min=float(arr[:, 1].min()), y_max=float(arr[:, 1].max()),
            z_min=float(arr[:, 2].min()), z_max=float(arr[:, 2].max())
        )

    def expand(self, margin: float) -> 'BoundingBox3D':
        """Create expanded bounding box."""
        return BoundingBox3D(
            self.x_min - margin, self.x_max + margin,
            self.y_min - margin, self.y_max + margin,
            self.z_min - margin, self.z_max + margin
        )

    def intersects(self, other: 'BoundingBox3D') -> bool:
        """Check if this box intersects another."""
        return not (
            self.x_max < other.x_min or self.x_min > other.x_max or
            self.y_max < other.y_min or self.y_min > other.y_max or
            self.z_max < other.z_min or self.z_min > other.z_max
        )


class SpatialChecker:
    """
    Spatial analysis for trajectory conflict detection.

    Handles 3D distance calculations, bounding box filtering,
    and altitude separation verification.
    """

    def __init__(self, safety_buffer: float = 10.0):
        if safety_buffer <= 0:
            raise ValueError("safety_buffer must be positive")
        self.safety_buffer = safety_buffer

    def distance_3d(self, point_a: np.ndarray, point_b: np.ndarray) -> float:
        """Calculate 3D Euclidean distance between two points."""
        return float(np.linalg.norm(np.array(point_a) - np.array(point_b)))

    def is_within_buffer(self, point_a: np.ndarray, point_b: np.ndarray) -> bool:
        """Check if two points are within safety buffer."""
        return self.distance_3d(point_a, point_b) < self.safety_buffer

    def bounding_boxes_intersect(
        self, primary: Trajectory, other: Trajectory, margin: Optional[float] = None
    ) -> bool:
        """Check if trajectory bounding boxes intersect."""
        m = margin if margin is not None else self.safety_buffer
        bbox_primary = BoundingBox3D.from_trajectory(primary).expand(m)
        bbox_other = BoundingBox3D.from_trajectory(other)
        return bbox_primary.intersects(bbox_other)

    def check_altitude_separation(
        self, primary: Trajectory, other: Trajectory, required: Optional[float] = None
    ) -> bool:
        """Check if trajectories are separated by altitude alone."""
        sep = required or self.safety_buffer
        bp = BoundingBox3D.from_trajectory(primary)
        bo = BoundingBox3D.from_trajectory(other)
        return bp.z_min > bo.z_max + sep or bp.z_max < bo.z_min - sep

    def find_conflict_points(
        self, primary: Trajectory, other: Trajectory,
        t_start: float, t_end: float, resolution: float = 0.1
    ) -> List[Tuple[float, np.ndarray, np.ndarray, float]]:
        """Find all time points where trajectories are within safety buffer."""
        conflicts = []
        for t in np.arange(t_start, t_end, resolution):
            pos_p = primary.get_position_at_time(t)
            pos_o = other.get_position_at_time(t)
            if pos_p is None or pos_o is None:
                continue
            pos_p, pos_o = np.array(pos_p), np.array(pos_o)
            dist = self.distance_3d(pos_p, pos_o)
            if dist < self.safety_buffer:
                conflicts.append((t, pos_p, pos_o, dist))
        return conflicts

    def analyze_proximity(
        self, primary: Trajectory, other: Trajectory,
        t_start: float, t_end: float, resolution: float = 0.1
    ) -> Tuple[float, float, float]:
        """Analyze proximity; returns (min_dist, time_at_min, within_buffer)."""
        min_dist, min_time = float('inf'), t_start
        for t in np.arange(t_start, t_end, resolution):
            pos_p = primary.get_position_at_time(t)
            pos_o = other.get_position_at_time(t)
            if pos_p is None or pos_o is None:
                continue
            dist = self.distance_3d(np.array(pos_p), np.array(pos_o))
            if dist < min_dist:
                min_dist, min_time = dist, t
        return min_dist, min_time, min_dist < self.safety_buffer

    def filter_candidates(self, primary: Trajectory, others: List[Trajectory]) -> List[Trajectory]:
        """Filter trajectories that could spatially conflict with primary."""
        return [
            o for o in others
            if not self.check_altitude_separation(primary, o)
            and self.bounding_boxes_intersect(primary, o)
        ]


def check_spatial_conflict(
    pos_a: Tuple[float, float, float],
    pos_b: Tuple[float, float, float],
    safety_buffer: float = 10.0
) -> bool:
    """Quick check if two positions are in conflict."""
    return float(np.linalg.norm(np.array(pos_a) - np.array(pos_b))) < safety_buffer


def calculate_min_separation(
    primary: Trajectory, other: Trajectory,
    t_start: float, t_end: float, resolution: float = 0.1
) -> Tuple[float, float]:
    """Calculate minimum separation between trajectories."""
    checker = SpatialChecker()
    min_dist, min_time, _ = checker.analyze_proximity(primary, other, t_start, t_end, resolution)
    return min_dist, min_time
