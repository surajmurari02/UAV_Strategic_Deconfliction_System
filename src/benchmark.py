"""
Benchmark Module for UAV Strategic Deconfliction System.

This module provides performance benchmarking capabilities to measure
and compare the efficiency of the deconfliction algorithms.

Features:
- Synthetic scenario generation with configurable density
- Standard vs CPA-optimized comparison
- Performance metrics collection and reporting
- Statistical analysis of execution times
"""

from __future__ import annotations

import time
import random
import statistics
from typing import List, Dict, Any, Tuple, Optional
from dataclasses import dataclass, field

from src.core.models import Mission, Flight, Waypoint, PerformanceMetrics
from src.services.deconfliction_service import DeconflictionService
from src.core.conflict_detection import ConflictDetector
from src.core.trajectory import Trajectory


@dataclass
class BenchmarkConfig:
    """Configuration for benchmark runs."""
    num_flights: int = 10
    mission_duration: float = 60.0
    area_size: float = 500.0  # meters
    altitude_range: Tuple[float, float] = (30.0, 100.0)
    waypoints_per_flight: int = 3
    safety_buffer: float = 10.0
    time_resolution: float = 0.1
    seed: Optional[int] = 42


@dataclass
class BenchmarkResult:
    """Result of a benchmark run."""
    config: BenchmarkConfig
    standard_time_ms: float = 0.0
    optimized_time_ms: float = 0.0
    speedup_factor: float = 1.0
    segments_checked: int = 0
    segments_pruned: int = 0
    pruning_efficiency: float = 0.0
    conflicts_detected: int = 0
    samples_checked: int = 0

    def to_dict(self) -> Dict[str, Any]:
        return {
            "num_flights": self.config.num_flights,
            "area_size": self.config.area_size,
            "standard_time_ms": round(self.standard_time_ms, 3),
            "optimized_time_ms": round(self.optimized_time_ms, 3),
            "speedup_factor": round(self.speedup_factor, 2),
            "segments_checked": self.segments_checked,
            "segments_pruned": self.segments_pruned,
            "pruning_efficiency_percent": round(self.pruning_efficiency, 2),
            "conflicts_detected": self.conflicts_detected,
            "samples_checked": self.samples_checked
        }


class SyntheticScenarioGenerator:
    """Generates synthetic scenarios for benchmarking."""

    def __init__(self, config: BenchmarkConfig):
        self.config = config
        if config.seed is not None:
            random.seed(config.seed)

    def generate_mission(self) -> Mission:
        """Generate a random primary mission."""
        waypoints = self._generate_waypoints(self.config.waypoints_per_flight)
        return Mission.from_waypoint_list(
            drone_id="primary_mission",
            waypoints=waypoints,
            start_time=0.0,
            end_time=self.config.mission_duration
        )

    def generate_flights(self, count: int) -> List[Flight]:
        """Generate random flights."""
        flights = []
        for i in range(count):
            waypoints = self._generate_timed_waypoints(
                self.config.waypoints_per_flight,
                f"flight_{i:03d}"
            )
            flights.append(Flight.from_waypoint_list(
                drone_id=f"flight_{i:03d}",
                waypoints=waypoints
            ))
        return flights

    def _generate_waypoints(self, count: int) -> List[Waypoint]:
        """Generate random waypoints without timestamps."""
        waypoints = []
        for _ in range(count):
            waypoints.append(Waypoint(
                x=random.uniform(0, self.config.area_size),
                y=random.uniform(0, self.config.area_size),
                z=random.uniform(*self.config.altitude_range)
            ))
        return waypoints

    def _generate_timed_waypoints(
        self,
        count: int,
        drone_id: str
    ) -> List[Waypoint]:
        """Generate random waypoints with timestamps."""
        # Random start time within mission window
        start_offset = random.uniform(0, self.config.mission_duration * 0.3)
        duration = random.uniform(
            self.config.mission_duration * 0.3,
            self.config.mission_duration * 0.8
        )

        waypoints = []
        for i in range(count):
            t = start_offset + (i / (count - 1)) * duration if count > 1 else start_offset
            waypoints.append(Waypoint(
                x=random.uniform(0, self.config.area_size),
                y=random.uniform(0, self.config.area_size),
                z=random.uniform(*self.config.altitude_range),
                timestamp=t
            ))
        return waypoints


class Benchmarker:
    """
    Benchmarking tool for deconfliction performance analysis.

    Compares standard sampling approach vs CPA-optimized approach
    and collects detailed performance metrics.
    """

    def __init__(self, verbose: bool = False):
        self.verbose = verbose
        self.results: List[BenchmarkResult] = []

    def run_benchmark(
        self,
        config: BenchmarkConfig,
        iterations: int = 3
    ) -> BenchmarkResult:
        """
        Run a benchmark with the given configuration.

        Args:
            config: Benchmark configuration
            iterations: Number of iterations for averaging

        Returns:
            BenchmarkResult with timing and metrics
        """
        generator = SyntheticScenarioGenerator(config)
        mission = generator.generate_mission()
        flights = generator.generate_flights(config.num_flights)

        standard_times = []
        optimized_times = []
        last_metrics = None
        last_conflicts = 0

        for i in range(iterations):
            # Reset seed for consistent scenarios across iterations
            if config.seed is not None:
                random.seed(config.seed + i)

            # Standard approach (CPA disabled)
            service_std = DeconflictionService(
                safety_buffer=config.safety_buffer,
                time_resolution=config.time_resolution
            )
            service_std.detector.use_cpa_optimization = False

            start = time.perf_counter()
            result_std = service_std.check_mission(mission, flights)
            standard_times.append((time.perf_counter() - start) * 1000)

            # Optimized approach (CPA enabled)
            service_opt = DeconflictionService(
                safety_buffer=config.safety_buffer,
                time_resolution=config.time_resolution
            )
            service_opt.detector.use_cpa_optimization = True

            start = time.perf_counter()
            result_opt = service_opt.check_mission(mission, flights)
            optimized_times.append((time.perf_counter() - start) * 1000)

            last_metrics = result_opt.performance
            last_conflicts = result_opt.conflict_count

        avg_standard = statistics.mean(standard_times)
        avg_optimized = statistics.mean(optimized_times)

        result = BenchmarkResult(
            config=config,
            standard_time_ms=avg_standard,
            optimized_time_ms=avg_optimized,
            speedup_factor=avg_standard / avg_optimized if avg_optimized > 0 else 1.0,
            segments_checked=last_metrics.segments_checked if last_metrics else 0,
            segments_pruned=last_metrics.segments_pruned if last_metrics else 0,
            pruning_efficiency=last_metrics.pruning_efficiency if last_metrics else 0.0,
            conflicts_detected=last_conflicts,
            samples_checked=last_metrics.time_samples_checked if last_metrics else 0
        )

        self.results.append(result)

        if self.verbose:
            self._print_result(result)

        return result

    def run_density_sweep(
        self,
        flight_counts: List[int] = None,
        iterations: int = 3
    ) -> List[BenchmarkResult]:
        """
        Run benchmarks across different airspace densities.

        Args:
            flight_counts: List of flight counts to test
            iterations: Number of iterations per configuration

        Returns:
            List of BenchmarkResults
        """
        if flight_counts is None:
            flight_counts = [5, 10, 20, 50, 100]

        results = []
        for count in flight_counts:
            config = BenchmarkConfig(num_flights=count)
            result = self.run_benchmark(config, iterations)
            results.append(result)

        return results

    def run_area_sweep(
        self,
        area_sizes: List[float] = None,
        iterations: int = 3
    ) -> List[BenchmarkResult]:
        """
        Run benchmarks across different area sizes (affects density).

        Args:
            area_sizes: List of area sizes to test (in meters)
            iterations: Number of iterations per configuration

        Returns:
            List of BenchmarkResults
        """
        if area_sizes is None:
            area_sizes = [100.0, 250.0, 500.0, 1000.0]

        results = []
        for area in area_sizes:
            config = BenchmarkConfig(area_size=area, num_flights=20)
            result = self.run_benchmark(config, iterations)
            results.append(result)

        return results

    def _print_result(self, result: BenchmarkResult) -> None:
        """Print a benchmark result."""
        print(f"\n{'='*60}")
        print(f"Benchmark: {result.config.num_flights} flights, "
              f"{result.config.area_size}m area")
        print(f"{'='*60}")
        print(f"  Standard time:    {result.standard_time_ms:8.2f} ms")
        print(f"  Optimized time:   {result.optimized_time_ms:8.2f} ms")
        print(f"  Speedup factor:   {result.speedup_factor:8.2f}x")
        print(f"  Pruning efficiency: {result.pruning_efficiency:6.1f}%")
        print(f"  Segments checked: {result.segments_checked}")
        print(f"  Segments pruned:  {result.segments_pruned}")
        print(f"  Conflicts found:  {result.conflicts_detected}")

    def get_summary_report(self) -> str:
        """Generate a summary report of all benchmark results."""
        if not self.results:
            return "No benchmark results available."

        lines = [
            "",
            "=" * 70,
            " DECONFLICTION PERFORMANCE BENCHMARK REPORT",
            "=" * 70,
            "",
            f"{'Flights':>8} | {'Area':>8} | {'Std(ms)':>10} | {'Opt(ms)':>10} | "
            f"{'Speedup':>8} | {'Prune%':>8}",
            "-" * 70
        ]

        for r in self.results:
            lines.append(
                f"{r.config.num_flights:>8} | {r.config.area_size:>8.0f} | "
                f"{r.standard_time_ms:>10.2f} | {r.optimized_time_ms:>10.2f} | "
                f"{r.speedup_factor:>7.2f}x | {r.pruning_efficiency:>7.1f}%"
            )

        lines.append("-" * 70)

        # Calculate averages
        avg_speedup = statistics.mean(r.speedup_factor for r in self.results)
        avg_pruning = statistics.mean(r.pruning_efficiency for r in self.results)

        lines.append(f"Average speedup: {avg_speedup:.2f}x")
        lines.append(f"Average pruning efficiency: {avg_pruning:.1f}%")
        lines.append("")

        return "\n".join(lines)


def run_quick_benchmark() -> str:
    """Run a quick benchmark and return summary."""
    benchmarker = Benchmarker(verbose=False)
    benchmarker.run_density_sweep([5, 10, 20, 50])
    return benchmarker.get_summary_report()


def run_full_benchmark() -> str:
    """Run a comprehensive benchmark and return summary."""
    benchmarker = Benchmarker(verbose=True)

    print("\n--- Density Sweep ---")
    benchmarker.run_density_sweep([5, 10, 20, 50, 100])

    print("\n--- Area Sweep ---")
    benchmarker.run_area_sweep([100.0, 250.0, 500.0, 1000.0])

    return benchmarker.get_summary_report()


if __name__ == "__main__":
    print(run_full_benchmark())
