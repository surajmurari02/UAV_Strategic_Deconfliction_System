"""
Spatial Indexing Module for UAV Strategic Deconfliction.

Provides efficient spatial data structures for fast trajectory queries:
- KD-Tree for nearest neighbor and range queries
- Grid-based spatial hashing for bounding box queries
- R-Tree style indexing for trajectory bounding boxes

These indices accelerate conflict detection by quickly filtering
trajectories that cannot possibly intersect.
"""

from __future__ import annotations

import math
from typing import List, Tuple, Optional, Dict, Set, Any
from dataclasses import dataclass, field
from heapq import heappush, heappop

from .models import Waypoint, TimeWindow
from .trajectory import Trajectory


@dataclass
class BoundingBox:
    """3D axis-aligned bounding box with time dimension."""
    x_min: float
    x_max: float
    y_min: float
    y_max: float
    z_min: float
    z_max: float
    t_min: float = 0.0
    t_max: float = float('inf')

    @classmethod
    def from_trajectory(cls, trajectory: Trajectory, margin: float = 0.0) -> BoundingBox:
        """Create bounding box from trajectory with optional margin."""
        coords = trajectory.get_waypoints_as_tuples()
        if not coords:
            return cls(0, 0, 0, 0, 0, 0)

        xs, ys, zs = zip(*coords)
        return cls(
            x_min=min(xs) - margin,
            x_max=max(xs) + margin,
            y_min=min(ys) - margin,
            y_max=max(ys) + margin,
            z_min=min(zs) - margin,
            z_max=max(zs) + margin,
            t_min=trajectory.start_time,
            t_max=trajectory.end_time
        )

    def intersects(self, other: BoundingBox) -> bool:
        """Check if two bounding boxes intersect."""
        return (
            self.x_min <= other.x_max and self.x_max >= other.x_min and
            self.y_min <= other.y_max and self.y_max >= other.y_min and
            self.z_min <= other.z_max and self.z_max >= other.z_min and
            self.t_min <= other.t_max and self.t_max >= other.t_min
        )

    def contains_point(self, x: float, y: float, z: float) -> bool:
        """Check if bounding box contains a point."""
        return (
            self.x_min <= x <= self.x_max and
            self.y_min <= y <= self.y_max and
            self.z_min <= z <= self.z_max
        )

    def expand(self, margin: float) -> BoundingBox:
        """Return expanded bounding box."""
        return BoundingBox(
            x_min=self.x_min - margin,
            x_max=self.x_max + margin,
            y_min=self.y_min - margin,
            y_max=self.y_max + margin,
            z_min=self.z_min - margin,
            z_max=self.z_max + margin,
            t_min=self.t_min,
            t_max=self.t_max
        )

    @property
    def center(self) -> Tuple[float, float, float]:
        """Center point of bounding box."""
        return (
            (self.x_min + self.x_max) / 2,
            (self.y_min + self.y_max) / 2,
            (self.z_min + self.z_max) / 2
        )

    @property
    def volume(self) -> float:
        """Volume of bounding box."""
        return (
            (self.x_max - self.x_min) *
            (self.y_max - self.y_min) *
            (self.z_max - self.z_min)
        )


@dataclass
class KDNode:
    """Node in KD-Tree."""
    point: Tuple[float, float, float]
    data: Any  # Associated data (e.g., trajectory)
    left: Optional[KDNode] = None
    right: Optional[KDNode] = None
    axis: int = 0  # Split axis (0=x, 1=y, 2=z)


class KDTree:
    """
    K-Dimensional Tree for efficient spatial queries.

    Supports:
    - Nearest neighbor queries: O(log n) average
    - Range queries: O(k + log n) where k is results
    - k-nearest neighbors: O(k log n)
    """

    def __init__(self, points: List[Tuple[Tuple[float, float, float], Any]] = None):
        """
        Initialize KD-Tree.

        Args:
            points: List of (point, data) tuples
        """
        self.root: Optional[KDNode] = None
        self.size = 0

        if points:
            self._build(points)

    def _build(self, points: List[Tuple[Tuple[float, float, float], Any]]):
        """Build tree from list of points."""
        if not points:
            return

        self.root = self._build_recursive(points, 0)
        self.size = len(points)

    def _build_recursive(
        self,
        points: List[Tuple[Tuple[float, float, float], Any]],
        depth: int
    ) -> Optional[KDNode]:
        """Recursively build tree."""
        if not points:
            return None

        axis = depth % 3  # Cycle through x, y, z

        # Sort by current axis and find median
        points.sort(key=lambda p: p[0][axis])
        median_idx = len(points) // 2

        point, data = points[median_idx]
        node = KDNode(
            point=point,
            data=data,
            axis=axis
        )

        node.left = self._build_recursive(points[:median_idx], depth + 1)
        node.right = self._build_recursive(points[median_idx + 1:], depth + 1)

        return node

    def insert(self, point: Tuple[float, float, float], data: Any):
        """Insert a point into the tree."""
        if self.root is None:
            self.root = KDNode(point=point, data=data, axis=0)
        else:
            self._insert_recursive(self.root, point, data, 0)
        self.size += 1

    def _insert_recursive(
        self,
        node: KDNode,
        point: Tuple[float, float, float],
        data: Any,
        depth: int
    ):
        """Recursively insert point."""
        axis = depth % 3

        if point[axis] < node.point[axis]:
            if node.left is None:
                node.left = KDNode(point=point, data=data, axis=(depth + 1) % 3)
            else:
                self._insert_recursive(node.left, point, data, depth + 1)
        else:
            if node.right is None:
                node.right = KDNode(point=point, data=data, axis=(depth + 1) % 3)
            else:
                self._insert_recursive(node.right, point, data, depth + 1)

    def nearest(
        self,
        query: Tuple[float, float, float],
        max_distance: float = float('inf')
    ) -> Optional[Tuple[Tuple[float, float, float], Any, float]]:
        """
        Find nearest point to query.

        Returns:
            Tuple of (point, data, distance) or None if tree is empty
        """
        if self.root is None:
            return None

        best = [None, None, float('inf')]  # [point, data, distance]
        self._nearest_recursive(self.root, query, best, max_distance, 0)

        if best[0] is None:
            return None
        return (best[0], best[1], best[2])

    def _nearest_recursive(
        self,
        node: Optional[KDNode],
        query: Tuple[float, float, float],
        best: List,
        max_distance: float,
        depth: int
    ):
        """Recursively find nearest."""
        if node is None:
            return

        # Calculate distance to current node
        dist = self._distance(query, node.point)
        if dist < best[2] and dist <= max_distance:
            best[0] = node.point
            best[1] = node.data
            best[2] = dist

        axis = depth % 3
        diff = query[axis] - node.point[axis]

        # Search the side containing query first
        if diff < 0:
            first, second = node.left, node.right
        else:
            first, second = node.right, node.left

        self._nearest_recursive(first, query, best, max_distance, depth + 1)

        # Check if we need to search the other side
        if abs(diff) < best[2]:
            self._nearest_recursive(second, query, best, max_distance, depth + 1)

    def range_query(
        self,
        center: Tuple[float, float, float],
        radius: float
    ) -> List[Tuple[Tuple[float, float, float], Any, float]]:
        """
        Find all points within radius of center.

        Returns:
            List of (point, data, distance) tuples
        """
        results = []
        if self.root:
            self._range_query_recursive(self.root, center, radius, results, 0)
        return results

    def _range_query_recursive(
        self,
        node: Optional[KDNode],
        center: Tuple[float, float, float],
        radius: float,
        results: List,
        depth: int
    ):
        """Recursively find points in range."""
        if node is None:
            return

        dist = self._distance(center, node.point)
        if dist <= radius:
            results.append((node.point, node.data, dist))

        axis = depth % 3
        diff = center[axis] - node.point[axis]

        # Search relevant children
        if diff - radius <= 0:
            self._range_query_recursive(node.left, center, radius, results, depth + 1)
        if diff + radius >= 0:
            self._range_query_recursive(node.right, center, radius, results, depth + 1)

    def k_nearest(
        self,
        query: Tuple[float, float, float],
        k: int
    ) -> List[Tuple[Tuple[float, float, float], Any, float]]:
        """
        Find k nearest points to query.

        Returns:
            List of (point, data, distance) tuples sorted by distance
        """
        if self.root is None or k <= 0:
            return []

        # Use max-heap (negative distances) to track k best
        heap = []
        self._k_nearest_recursive(self.root, query, k, heap, 0)

        # Convert to sorted list
        results = [(-d, p, data) for d, p, data in heap]
        results.sort()
        return [(p, data, -d) for d, p, data in results]

    def _k_nearest_recursive(
        self,
        node: Optional[KDNode],
        query: Tuple[float, float, float],
        k: int,
        heap: List,
        depth: int
    ):
        """Recursively find k nearest."""
        if node is None:
            return

        dist = self._distance(query, node.point)

        if len(heap) < k:
            heappush(heap, (-dist, node.point, node.data))
        elif dist < -heap[0][0]:
            heappop(heap)
            heappush(heap, (-dist, node.point, node.data))

        axis = depth % 3
        diff = query[axis] - node.point[axis]

        if diff < 0:
            first, second = node.left, node.right
        else:
            first, second = node.right, node.left

        self._k_nearest_recursive(first, query, k, heap, depth + 1)

        if len(heap) < k or abs(diff) < -heap[0][0]:
            self._k_nearest_recursive(second, query, k, heap, depth + 1)

    @staticmethod
    def _distance(p1: Tuple[float, float, float], p2: Tuple[float, float, float]) -> float:
        """Euclidean distance between two points."""
        return math.sqrt(sum((a - b) ** 2 for a, b in zip(p1, p2)))


class SpatialGrid:
    """
    Grid-based spatial hashing for fast bounding box queries.

    Divides space into cells and tracks which trajectories
    pass through each cell.
    """

    def __init__(self, cell_size: float = 50.0):
        """
        Initialize spatial grid.

        Args:
            cell_size: Size of each grid cell in meters
        """
        self.cell_size = cell_size
        self._grid: Dict[Tuple[int, int, int], Set[str]] = {}
        self._trajectories: Dict[str, Trajectory] = {}
        self._bboxes: Dict[str, BoundingBox] = {}

    def insert(self, trajectory: Trajectory, margin: float = 0.0):
        """Insert trajectory into grid."""
        bbox = BoundingBox.from_trajectory(trajectory, margin)
        self._trajectories[trajectory.drone_id] = trajectory
        self._bboxes[trajectory.drone_id] = bbox

        # Find all cells the bounding box touches
        cells = self._get_cells_for_bbox(bbox)
        for cell in cells:
            if cell not in self._grid:
                self._grid[cell] = set()
            self._grid[cell].add(trajectory.drone_id)

    def remove(self, drone_id: str):
        """Remove trajectory from grid."""
        if drone_id not in self._trajectories:
            return

        bbox = self._bboxes[drone_id]
        cells = self._get_cells_for_bbox(bbox)

        for cell in cells:
            if cell in self._grid:
                self._grid[cell].discard(drone_id)
                if not self._grid[cell]:
                    del self._grid[cell]

        del self._trajectories[drone_id]
        del self._bboxes[drone_id]

    def query(self, trajectory: Trajectory, margin: float = 0.0) -> List[Trajectory]:
        """
        Find all trajectories that might intersect with given trajectory.

        Returns:
            List of potentially intersecting trajectories
        """
        bbox = BoundingBox.from_trajectory(trajectory, margin)
        cells = self._get_cells_for_bbox(bbox)

        candidate_ids: Set[str] = set()
        for cell in cells:
            if cell in self._grid:
                candidate_ids.update(self._grid[cell])

        # Filter by actual bounding box intersection
        results = []
        for drone_id in candidate_ids:
            if drone_id != trajectory.drone_id:
                other_bbox = self._bboxes[drone_id]
                if bbox.intersects(other_bbox):
                    results.append(self._trajectories[drone_id])

        return results

    def query_point(
        self,
        x: float, y: float, z: float,
        radius: float = 0.0
    ) -> List[Trajectory]:
        """
        Find all trajectories near a point.

        Returns:
            List of trajectories whose bounding boxes contain the point
        """
        cell = self._get_cell(x, y, z)

        # Check surrounding cells if radius > 0
        cells_to_check = [cell]
        if radius > 0:
            r_cells = int(math.ceil(radius / self.cell_size))
            for dx in range(-r_cells, r_cells + 1):
                for dy in range(-r_cells, r_cells + 1):
                    for dz in range(-r_cells, r_cells + 1):
                        cells_to_check.append((cell[0] + dx, cell[1] + dy, cell[2] + dz))

        candidate_ids: Set[str] = set()
        for c in cells_to_check:
            if c in self._grid:
                candidate_ids.update(self._grid[c])

        results = []
        for drone_id in candidate_ids:
            bbox = self._bboxes[drone_id]
            if radius > 0:
                expanded = bbox.expand(radius)
                if expanded.contains_point(x, y, z):
                    results.append(self._trajectories[drone_id])
            else:
                if bbox.contains_point(x, y, z):
                    results.append(self._trajectories[drone_id])

        return results

    def _get_cell(self, x: float, y: float, z: float) -> Tuple[int, int, int]:
        """Get grid cell for a point."""
        return (
            int(x // self.cell_size),
            int(y // self.cell_size),
            int(z // self.cell_size)
        )

    def _get_cells_for_bbox(self, bbox: BoundingBox) -> List[Tuple[int, int, int]]:
        """Get all cells that a bounding box touches."""
        min_cell = self._get_cell(bbox.x_min, bbox.y_min, bbox.z_min)
        max_cell = self._get_cell(bbox.x_max, bbox.y_max, bbox.z_max)

        cells = []
        for x in range(min_cell[0], max_cell[0] + 1):
            for y in range(min_cell[1], max_cell[1] + 1):
                for z in range(min_cell[2], max_cell[2] + 1):
                    cells.append((x, y, z))

        return cells

    @property
    def num_trajectories(self) -> int:
        """Number of indexed trajectories."""
        return len(self._trajectories)

    @property
    def num_cells(self) -> int:
        """Number of occupied cells."""
        return len(self._grid)


class TrajectoryIndex:
    """
    Combined spatial index for trajectories.

    Uses both KD-Tree (for point queries) and Grid (for range queries)
    to provide efficient spatial lookups.
    """

    def __init__(self, cell_size: float = 50.0):
        self.grid = SpatialGrid(cell_size)
        self.kdtree: Optional[KDTree] = None
        self._needs_rebuild = True
        self._trajectory_centers: List[Tuple[Tuple[float, float, float], Trajectory]] = []

    def insert(self, trajectory: Trajectory, safety_margin: float = 0.0):
        """Insert trajectory into index."""
        self.grid.insert(trajectory, safety_margin)

        # Track center for KD-Tree rebuild
        bbox = BoundingBox.from_trajectory(trajectory, safety_margin)
        self._trajectory_centers.append((bbox.center, trajectory))
        self._needs_rebuild = True

    def remove(self, drone_id: str):
        """Remove trajectory from index."""
        self.grid.remove(drone_id)
        self._trajectory_centers = [
            (c, t) for c, t in self._trajectory_centers
            if t.drone_id != drone_id
        ]
        self._needs_rebuild = True

    def query_candidates(
        self,
        trajectory: Trajectory,
        safety_margin: float = 0.0
    ) -> List[Trajectory]:
        """
        Get candidate trajectories that might conflict.

        Uses grid-based spatial filtering for efficiency.
        """
        return self.grid.query(trajectory, safety_margin)

    def query_nearest(
        self,
        point: Tuple[float, float, float],
        k: int = 5
    ) -> List[Trajectory]:
        """
        Find k trajectories nearest to a point.

        Uses KD-Tree for efficient nearest neighbor search.
        """
        if self._needs_rebuild:
            self._rebuild_kdtree()

        if self.kdtree is None:
            return []

        results = self.kdtree.k_nearest(point, k)
        return [data for _, data, _ in results]

    def query_range(
        self,
        center: Tuple[float, float, float],
        radius: float
    ) -> List[Trajectory]:
        """
        Find all trajectories within radius of a point.
        """
        return self.grid.query_point(center[0], center[1], center[2], radius)

    def _rebuild_kdtree(self):
        """Rebuild KD-Tree from trajectory centers."""
        if self._trajectory_centers:
            self.kdtree = KDTree(self._trajectory_centers)
        else:
            self.kdtree = None
        self._needs_rebuild = False

    def clear(self):
        """Clear all indices."""
        self.grid = SpatialGrid(self.grid.cell_size)
        self.kdtree = None
        self._trajectory_centers = []
        self._needs_rebuild = True
