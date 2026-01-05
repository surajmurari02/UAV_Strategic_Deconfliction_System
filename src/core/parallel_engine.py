"""
Parallel Processing Engine for UAV Strategic Deconfliction.

Provides multi-core processing capabilities for conflict detection:
- Thread pool for I/O-bound operations
- Process pool for CPU-bound conflict detection
- Batch processing with automatic load balancing
- Async-compatible interface

Achieves near-linear speedup on multi-core systems for large-scale scenarios.
"""

from __future__ import annotations

import os
import time
from typing import List, Tuple, Optional, Dict, Any, Callable
from dataclasses import dataclass, field
from concurrent.futures import ThreadPoolExecutor, ProcessPoolExecutor, as_completed
import multiprocessing as mp
from functools import partial

from .models import ConflictInfo, PerformanceMetrics
from .trajectory import Trajectory


@dataclass
class ParallelConfig:
    """Configuration for parallel processing."""
    max_workers: Optional[int] = None  # None = auto-detect
    use_processes: bool = True  # Use processes (vs threads)
    chunk_size: int = 10  # Trajectories per worker
    timeout: float = 300.0  # Seconds before timeout


@dataclass
class ParallelMetrics(PerformanceMetrics):
    """Extended metrics for parallel processing."""
    num_workers: int = 1
    chunks_processed: int = 0
    worker_times_ms: List[float] = field(default_factory=list)
    parallel_efficiency: float = 0.0

    @property
    def avg_worker_time_ms(self) -> float:
        """Average time per worker."""
        if not self.worker_times_ms:
            return 0.0
        return sum(self.worker_times_ms) / len(self.worker_times_ms)

    def to_dict(self) -> Dict[str, Any]:
        """Convert to dictionary."""
        base = super().to_dict()
        base.update({
            "num_workers": self.num_workers,
            "chunks_processed": self.chunks_processed,
            "avg_worker_time_ms": round(self.avg_worker_time_ms, 3),
            "parallel_efficiency_percent": round(self.parallel_efficiency, 2)
        })
        return base


def _detect_conflicts_worker(
    args: Tuple[Trajectory, List[Trajectory], float, float]
) -> Tuple[List[ConflictInfo], float]:
    """
    Worker function for parallel conflict detection.

    This function runs in a separate process/thread.
    """
    primary, others, safety_buffer, time_resolution = args

    # Import here to avoid circular imports in worker processes
    from .conflict_detection import ConflictDetector

    start = time.perf_counter()
    detector = ConflictDetector(
        safety_buffer=safety_buffer,
        time_resolution=time_resolution,
        use_cpa_optimization=True
    )
    conflicts, _ = detector.detect_conflicts(primary, others)
    elapsed = (time.perf_counter() - start) * 1000

    return conflicts, elapsed


def _detect_batch_worker(
    args: Tuple[Trajectory, List[Trajectory], float, float, int, int]
) -> Tuple[int, List[ConflictInfo], float]:
    """
    Worker function for batch processing.

    Returns chunk index for result ordering.
    """
    primary, chunk, safety_buffer, time_resolution, chunk_idx, _ = args

    from .conflict_detection import ConflictDetector

    start = time.perf_counter()
    detector = ConflictDetector(
        safety_buffer=safety_buffer,
        time_resolution=time_resolution,
        use_cpa_optimization=True
    )
    conflicts, _ = detector.detect_conflicts(primary, chunk)
    elapsed = (time.perf_counter() - start) * 1000

    return chunk_idx, conflicts, elapsed


class ParallelConflictDetector:
    """
    Parallel conflict detection using multiple CPU cores.

    Distributes trajectory checking across worker processes for
    near-linear speedup on multi-core systems.

    Usage:
        detector = ParallelConflictDetector(safety_buffer=10.0)
        conflicts, metrics = detector.detect_conflicts(primary, others)
    """

    def __init__(
        self,
        safety_buffer: float = 10.0,
        time_resolution: float = 0.1,
        config: Optional[ParallelConfig] = None
    ):
        self.safety_buffer = safety_buffer
        self.time_resolution = time_resolution
        self.config = config or ParallelConfig()

        # Auto-detect workers
        if self.config.max_workers is None:
            self.config.max_workers = max(1, mp.cpu_count() - 1)

        self._metrics = ParallelMetrics()

    def detect_conflicts(
        self,
        primary: Trajectory,
        others: List[Trajectory]
    ) -> Tuple[List[ConflictInfo], ParallelMetrics]:
        """
        Detect conflicts using parallel processing.

        Automatically chunks the work and distributes across workers.
        """
        start_time = time.perf_counter()
        self._metrics = ParallelMetrics(num_workers=self.config.max_workers)

        # For small workloads, use single-threaded
        if len(others) < self.config.chunk_size * 2:
            return self._detect_single_threaded(primary, others, start_time)

        # Chunk the trajectories
        chunks = self._create_chunks(others)
        self._metrics.chunks_processed = len(chunks)

        # Process in parallel
        all_conflicts = self._process_parallel(primary, chunks)

        # Finalize metrics
        self._metrics.execution_time_ms = (time.perf_counter() - start_time) * 1000
        self._calculate_efficiency()

        # Sort conflicts
        all_conflicts.sort(key=lambda c: (c.conflict_time_start, c.conflicting_drone_id))

        return all_conflicts, self._metrics

    def _detect_single_threaded(
        self,
        primary: Trajectory,
        others: List[Trajectory],
        start_time: float
    ) -> Tuple[List[ConflictInfo], ParallelMetrics]:
        """Fall back to single-threaded for small workloads."""
        from .conflict_detection import ConflictDetector

        detector = ConflictDetector(
            safety_buffer=self.safety_buffer,
            time_resolution=self.time_resolution,
            use_cpa_optimization=True
        )
        conflicts, base_metrics = detector.detect_conflicts(primary, others)

        self._metrics.execution_time_ms = (time.perf_counter() - start_time) * 1000
        self._metrics.segments_checked = base_metrics.segments_checked
        self._metrics.segments_pruned = base_metrics.segments_pruned
        self._metrics.time_samples_checked = base_metrics.time_samples_checked
        self._metrics.cpa_calculations = base_metrics.cpa_calculations
        self._metrics.num_workers = 1
        self._metrics.parallel_efficiency = 100.0

        return conflicts, self._metrics

    def _create_chunks(self, others: List[Trajectory]) -> List[List[Trajectory]]:
        """Split trajectories into chunks for parallel processing."""
        chunk_size = self.config.chunk_size
        return [
            others[i:i + chunk_size]
            for i in range(0, len(others), chunk_size)
        ]

    def _process_parallel(
        self,
        primary: Trajectory,
        chunks: List[List[Trajectory]]
    ) -> List[ConflictInfo]:
        """Process chunks in parallel using process pool."""
        all_conflicts: List[ConflictInfo] = []

        # Prepare arguments for workers
        args_list = [
            (primary, chunk, self.safety_buffer, self.time_resolution, idx, len(chunks))
            for idx, chunk in enumerate(chunks)
        ]

        # Use process pool for CPU-bound work
        executor_class = ProcessPoolExecutor if self.config.use_processes else ThreadPoolExecutor

        try:
            with executor_class(max_workers=self.config.max_workers) as executor:
                futures = {
                    executor.submit(_detect_batch_worker, args): idx
                    for idx, args in enumerate(args_list)
                }

                for future in as_completed(futures, timeout=self.config.timeout):
                    try:
                        chunk_idx, conflicts, elapsed = future.result()
                        all_conflicts.extend(conflicts)
                        self._metrics.worker_times_ms.append(elapsed)
                    except Exception as e:
                        # Log error but continue with other chunks
                        print(f"Worker error: {e}")

        except Exception as e:
            # Fall back to sequential on parallel failure
            print(f"Parallel processing failed: {e}, falling back to sequential")
            for args in args_list:
                _, conflicts, elapsed = _detect_batch_worker(args)
                all_conflicts.extend(conflicts)
                self._metrics.worker_times_ms.append(elapsed)

        return all_conflicts

    def _calculate_efficiency(self):
        """Calculate parallel efficiency."""
        if not self._metrics.worker_times_ms:
            self._metrics.parallel_efficiency = 0.0
            return

        total_worker_time = sum(self._metrics.worker_times_ms)
        wall_time = self._metrics.execution_time_ms

        if wall_time > 0:
            # Efficiency = (sequential time) / (parallel time * num_workers)
            # Approximated as: total_worker_time / (wall_time * num_workers)
            self._metrics.parallel_efficiency = min(100.0,
                (total_worker_time / (wall_time * self._metrics.num_workers)) * 100
            )


class AsyncConflictDetector:
    """
    Async-compatible conflict detector for integration with async frameworks.

    Uses thread pool internally to avoid blocking the event loop.
    """

    def __init__(
        self,
        safety_buffer: float = 10.0,
        time_resolution: float = 0.1,
        max_workers: int = 4
    ):
        self.safety_buffer = safety_buffer
        self.time_resolution = time_resolution
        self._executor = ThreadPoolExecutor(max_workers=max_workers)

    async def detect_conflicts_async(
        self,
        primary: Trajectory,
        others: List[Trajectory]
    ) -> Tuple[List[ConflictInfo], PerformanceMetrics]:
        """
        Async conflict detection.

        Can be awaited in async context without blocking.
        """
        import asyncio

        loop = asyncio.get_event_loop()
        return await loop.run_in_executor(
            self._executor,
            self._detect_sync,
            primary,
            others
        )

    def _detect_sync(
        self,
        primary: Trajectory,
        others: List[Trajectory]
    ) -> Tuple[List[ConflictInfo], PerformanceMetrics]:
        """Synchronous detection for thread pool."""
        from .conflict_detection import ConflictDetector

        detector = ConflictDetector(
            safety_buffer=self.safety_buffer,
            time_resolution=self.time_resolution,
            use_cpa_optimization=True
        )
        return detector.detect_conflicts(primary, others)

    def shutdown(self):
        """Shutdown the executor."""
        self._executor.shutdown(wait=True)


def detect_parallel(
    primary: Trajectory,
    others: List[Trajectory],
    safety_buffer: float = 10.0,
    time_resolution: float = 0.1,
    max_workers: Optional[int] = None
) -> Tuple[List[ConflictInfo], ParallelMetrics]:
    """
    Convenience function for parallel conflict detection.

    Args:
        primary: Primary trajectory
        others: List of other trajectories
        safety_buffer: Minimum separation distance
        time_resolution: Sampling interval
        max_workers: Number of worker processes

    Returns:
        Tuple of (conflicts, metrics)
    """
    config = ParallelConfig(max_workers=max_workers)
    detector = ParallelConflictDetector(
        safety_buffer=safety_buffer,
        time_resolution=time_resolution,
        config=config
    )
    return detector.detect_conflicts(primary, others)


def get_optimal_workers() -> int:
    """Get optimal number of workers for current system."""
    cpu_count = mp.cpu_count()
    # Leave one core for main process and OS
    return max(1, cpu_count - 1)
