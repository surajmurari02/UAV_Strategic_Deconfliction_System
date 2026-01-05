"""
Core modules for UAV Strategic Deconfliction System.

This package contains the fundamental components:
- models: Data classes (Waypoint, Mission, Flight, ConflictInfo, etc.)
- trajectory: Trajectory representation and interpolation
- interpolation: Linear interpolation utilities
- conflict_detection: CPA-optimized conflict detection
- advanced_algorithms: Hierarchical and incremental optimization
- spatial_index: KD-Tree and spatial grid indexing
- parallel_engine: Multi-core parallel processing
"""

from .models import (
    Waypoint,
    Mission,
    Flight,
    ConflictInfo,
    DeconflictionResult,
    DeconflictionStatus,
    PerformanceMetrics,
)

from .trajectory import Trajectory
from .interpolation import (
    interpolate_position,
    interpolate_waypoint,
    calculate_segment_distances,
    InterpolationSegment,
)
from .conflict_detection import ConflictDetector

# Optional advanced modules
try:
    from .advanced_algorithms import (
        HierarchicalConflictDetector,
        IncrementalConflictDetector,
        CombinedOptimizedDetector,
        AdvancedMetrics,
    )
except ImportError:
    pass

try:
    from .spatial_index import (
        BoundingBox,
        KDTree,
        SpatialGrid,
        TrajectoryIndex,
    )
except ImportError:
    pass

try:
    from .parallel_engine import (
        ParallelConflictDetector,
        AsyncConflictDetector,
        ParallelConfig,
        ParallelMetrics,
        detect_parallel,
        get_optimal_workers,
    )
except ImportError:
    pass

__all__ = [
    # Models
    "Waypoint",
    "Mission",
    "Flight",
    "ConflictInfo",
    "DeconflictionResult",
    "DeconflictionStatus",
    "PerformanceMetrics",
    # Core
    "Trajectory",
    "interpolate_position",
    "interpolate_waypoint",
    "calculate_segment_distances",
    "InterpolationSegment",
    "ConflictDetector",
    # Advanced (optional)
    "HierarchicalConflictDetector",
    "IncrementalConflictDetector",
    "CombinedOptimizedDetector",
    "AdvancedMetrics",
    # Spatial (optional)
    "BoundingBox",
    "KDTree",
    "SpatialGrid",
    "TrajectoryIndex",
    # Parallel (optional)
    "ParallelConflictDetector",
    "AsyncConflictDetector",
    "ParallelConfig",
    "ParallelMetrics",
    "detect_parallel",
    "get_optimal_workers",
]
