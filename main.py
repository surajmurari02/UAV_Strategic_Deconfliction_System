#!/usr/bin/env python3
"""
UAV Strategic Deconfliction System - Main Entry Point

This script demonstrates the deconfliction system by running multiple
scenarios and generating visualizations.

Usage:
    python main.py                      # Run all demo scenarios
    python main.py --quick              # Quick demo (fewer visualizations)
    python main.py --benchmark          # Run performance benchmarks
    python main.py --verbose            # Show detailed performance metrics
    python main.py --parallel           # Enable parallel processing
    python main.py --hierarchical       # Enable hierarchical checking
    python main.py --cached             # Enable incremental caching
    python main.py --spatial            # Enable spatial indexing
    python main.py --optimized          # Enable ALL optimizations
    python main.py --workers 8          # Set number of parallel workers

Output:
    - Console output with deconfliction results
    - Visualization files in ./output/ directory
    - JSON results for each scenario
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path
from typing import List, Dict, Any

# Add src to path for imports
sys.path.insert(0, str(Path(__file__).parent))

from src.core.models import Mission, Flight, Waypoint, DeconflictionResult
from src.core.trajectory import Trajectory
from src.services.deconfliction_service import DeconflictionService
from src.simulation.scenario_generator import ScenarioGenerator, Scenario
from src.simulation.visualizer import TrajectoryVisualizer, visualize_scenario

# Optional reporting modules
try:
    from src.reporting.html_report import HTMLReportGenerator, ReportConfig
    from src.reporting.executive_summary import ExecutiveSummaryGenerator, SummaryConfig
    REPORTING_AVAILABLE = True
except ImportError:
    REPORTING_AVAILABLE = False

# Optional 4D visualization
try:
    from src.simulation.visualizer_4d import Visualizer4D, VisualizationConfig
    VISUALIZER_4D_AVAILABLE = True
except ImportError:
    VISUALIZER_4D_AVAILABLE = False

# Optional advanced optimizations
try:
    from src.core.advanced_algorithms import (
        HierarchicalConflictDetector,
        IncrementalConflictDetector,
        CombinedOptimizedDetector
    )
    ADVANCED_AVAILABLE = True
except ImportError:
    ADVANCED_AVAILABLE = False

try:
    from src.core.parallel_engine import (
        ParallelConflictDetector,
        ParallelConfig,
        detect_parallel,
        get_optimal_workers
    )
    PARALLEL_AVAILABLE = True
except ImportError:
    PARALLEL_AVAILABLE = False

try:
    from src.core.spatial_index import TrajectoryIndex, KDTree
    SPATIAL_AVAILABLE = True
except ImportError:
    SPATIAL_AVAILABLE = False


# Configuration
DEFAULT_SAFETY_BUFFER = 10.0  # meters
DEFAULT_TIME_RESOLUTION = 0.1  # seconds
OUTPUT_DIR = "output"


def print_header(text: str, char: str = "="):
    """Print a formatted header."""
    print(f"\n{char * 60}")
    print(f" {text}")
    print(f"{char * 60}")


def print_result(result: DeconflictionResult, scenario_name: str, verbose: bool = False):
    """Print a formatted deconfliction result."""
    print(f"\nScenario: {scenario_name}")
    print(f"  Status: {result.status.value}")
    print(f"  Checked flights: {result.checked_flights}")
    print(f"  Safety buffer: {result.safety_buffer}m")

    if result.has_conflicts:
        print(f"  Conflicts found: {result.conflict_count}")
        for i, conflict in enumerate(result.conflicts, 1):
            print(f"\n  Conflict {i}:")
            print(f"    Drone: {conflict.conflicting_drone_id}")
            print(f"    Time window: {conflict.conflict_time_start:.2f}s - {conflict.conflict_time_end:.2f}s")
            print(f"    Location: ({conflict.conflict_location[0]:.1f}, "
                  f"{conflict.conflict_location[1]:.1f}, "
                  f"{conflict.conflict_location[2]:.1f})")
            print(f"    Min separation: {conflict.min_separation_distance:.2f}m")
    else:
        print("  No conflicts - mission is CLEAR")

    # Show performance metrics if verbose
    if verbose:
        perf = result.performance
        print(f"\n  Performance Metrics:")
        print(f"    Execution time: {perf.execution_time_ms:.2f}ms")
        print(f"    Segments checked: {perf.segments_checked}")
        print(f"    Segments pruned: {perf.segments_pruned}")
        print(f"    Pruning efficiency: {perf.pruning_efficiency:.1f}%")
        print(f"    Speedup factor: {perf.speedup_factor:.2f}x")
        print(f"    CPA calculations: {perf.cpa_calculations}")
        print(f"    Time samples: {perf.time_samples_checked}")


def run_scenario(
    service: DeconflictionService,
    scenario: Scenario,
    output_dir: str,
    create_visualizations: bool = True,
    create_animations: bool = True,
    verbose: bool = False
) -> Dict[str, Any]:
    """
    Run a single scenario and optionally create visualizations.

    Args:
        service: Deconfliction service instance
        scenario: Scenario to run
        output_dir: Directory for output files
        create_visualizations: Create 2D/3D plots
        create_animations: Create animated GIF
        verbose: Show detailed performance metrics

    Returns:
        Dictionary with results and output paths
    """
    # Run deconfliction check
    result = service.check_mission(
        scenario.primary_mission,
        scenario.other_flights
    )

    # Verify against expected result
    expected = "CLEAR" if scenario.expected_clear else "CONFLICT"
    actual = result.status.value
    passed = (scenario.expected_clear == result.is_clear)

    # Print result
    print_result(result, scenario.name, verbose=verbose)
    print(f"  Expected: {expected} | Actual: {actual} | {'PASS' if passed else 'FAIL'}")

    output_paths = {}

    if create_visualizations:
        # Create trajectories for visualization
        primary_traj = Trajectory.from_mission(scenario.primary_mission)
        other_trajs = [Trajectory.from_flight(f) for f in scenario.other_flights]

        output_paths = visualize_scenario(
            scenario_name=scenario.name,
            primary=primary_traj,
            others=other_trajs,
            result=result,
            output_dir=output_dir,
            create_2d=True,
            create_3d=True,
            create_animation=create_animations,
            safety_buffer=scenario.safety_buffer
        )

    # Prepare return data
    return {
        "scenario_name": scenario.name,
        "description": scenario.description,
        "result": result.to_dict(),
        "expected_clear": scenario.expected_clear,
        "passed": passed,
        "output_paths": output_paths
    }


def run_demo(
    quick: bool = False,
    output_dir: str = OUTPUT_DIR,
    verbose: bool = False
) -> List[Dict[str, Any]]:
    """
    Run demonstration scenarios.

    Args:
        quick: If True, skip animations for faster execution
        output_dir: Output directory for files
        verbose: Show detailed performance metrics

    Returns:
        List of scenario results
    """
    print_header("UAV Strategic Deconfliction System - Demo")

    # Create output directory
    Path(output_dir).mkdir(parents=True, exist_ok=True)

    # Initialize service and generator
    service = DeconflictionService(
        safety_buffer=DEFAULT_SAFETY_BUFFER,
        time_resolution=DEFAULT_TIME_RESOLUTION
    )
    generator = ScenarioGenerator(safety_buffer=DEFAULT_SAFETY_BUFFER)

    # Get demo scenarios
    scenarios = generator.get_demo_scenarios()

    print(f"\nRunning {len(scenarios)} demo scenarios...")
    print(f"Safety buffer: {DEFAULT_SAFETY_BUFFER}m")
    print(f"Time resolution: {DEFAULT_TIME_RESOLUTION}s")
    print(f"CPA Optimization: ENABLED")
    print(f"Output directory: {output_dir}/")

    results = []
    passed_count = 0

    for scenario in scenarios:
        print_header(f"Scenario: {scenario.name}", "-")

        result = run_scenario(
            service=service,
            scenario=scenario,
            output_dir=output_dir,
            create_visualizations=True,
            create_animations=not quick,
            verbose=verbose
        )
        results.append(result)

        if result["passed"]:
            passed_count += 1

    # Summary
    print_header("Demo Summary")
    print(f"Total scenarios: {len(scenarios)}")
    print(f"Passed: {passed_count}/{len(scenarios)}")

    if passed_count == len(scenarios):
        print("\nAll scenarios passed successfully!")
    else:
        print(f"\nWarning: {len(scenarios) - passed_count} scenario(s) did not match expected results")

    # Save summary JSON
    summary_path = Path(output_dir) / "demo_results.json"
    with open(summary_path, 'w') as f:
        json.dump(results, f, indent=2)
    print(f"\nResults saved to: {summary_path}")

    return results


def run_example_api_usage():
    """Demonstrate programmatic API usage."""
    print_header("API Usage Example")

    # Create a simple mission
    primary_mission = Mission.from_waypoint_list(
        drone_id="delivery_drone_001",
        waypoints=[
            Waypoint(x=0.0, y=0.0, z=50.0),
            Waypoint(x=100.0, y=50.0, z=50.0),
            Waypoint(x=200.0, y=100.0, z=50.0),
        ],
        start_time=0.0,
        end_time=60.0
    )

    # Define other flights in the airspace
    other_flights = [
        Flight.from_waypoint_list(
            drone_id="survey_drone_002",
            waypoints=[
                Waypoint(x=50.0, y=0.0, z=50.0, timestamp=20.0),
                Waypoint(x=50.0, y=100.0, z=50.0, timestamp=40.0),
            ]
        ),
        Flight.from_waypoint_list(
            drone_id="patrol_drone_003",
            waypoints=[
                Waypoint(x=0.0, y=80.0, z=100.0, timestamp=0.0),
                Waypoint(x=200.0, y=80.0, z=100.0, timestamp=60.0),
            ]
        ),
    ]

    # Create service and check mission
    service = DeconflictionService(safety_buffer=10.0)
    result = service.check_mission(primary_mission, other_flights)

    # Print results
    print("\n--- API Result ---")
    print(f"Status: {result.status.value}")
    print(f"Conflicts: {result.conflict_count}")

    # JSON output
    print("\n--- JSON Output ---")
    print(json.dumps(result.to_dict(), indent=2))

    # Summary
    print("\n--- Human-Readable Summary ---")
    print(service.get_status_summary(result))


def run_all_scenarios(output_dir: str = OUTPUT_DIR) -> List[Dict[str, Any]]:
    """
    Run all available test scenarios.

    Args:
        output_dir: Output directory for files

    Returns:
        List of scenario results
    """
    print_header("Running All Test Scenarios")

    Path(output_dir).mkdir(parents=True, exist_ok=True)

    service = DeconflictionService(
        safety_buffer=DEFAULT_SAFETY_BUFFER,
        time_resolution=DEFAULT_TIME_RESOLUTION
    )
    generator = ScenarioGenerator(safety_buffer=DEFAULT_SAFETY_BUFFER)
    scenarios = generator.get_all_scenarios()

    print(f"\nRunning {len(scenarios)} scenarios...")

    results = []
    passed_count = 0

    for scenario in scenarios:
        result = run_scenario(
            service=service,
            scenario=scenario,
            output_dir=output_dir,
            create_visualizations=True,
            create_animations=False  # Skip animations for speed
        )
        results.append(result)

        if result["passed"]:
            passed_count += 1
            status = "PASS"
        else:
            status = "FAIL"

        print(f"  [{status}] {scenario.name}")

    print(f"\nResults: {passed_count}/{len(scenarios)} passed")

    return results


def run_benchmark():
    """Run performance benchmarks."""
    from src.benchmark import run_full_benchmark
    print_header("UAV Deconfliction Performance Benchmark")
    print(run_full_benchmark())


def generate_presentation_outputs(
    results: List[Dict[str, Any]],
    output_dir: str,
    create_video: bool = True,
    create_html: bool = True,
    create_dashboard: bool = True
) -> Dict[str, str]:
    """
    Generate professional presentation outputs.

    Args:
        results: List of scenario results
        output_dir: Output directory
        create_video: Generate MP4 video
        create_html: Generate HTML report
        create_dashboard: Generate executive summary PNG

    Returns:
        Dictionary of generated file paths
    """
    output_paths = {}
    output_dir = Path(output_dir)
    output_dir.mkdir(parents=True, exist_ok=True)

    print_header("Generating Presentation Outputs")

    # Generate HTML Report
    if create_html and REPORTING_AVAILABLE:
        print("\nGenerating HTML Report...")
        html_gen = HTMLReportGenerator(ReportConfig(
            title="UAV Deconfliction Analysis Report",
            company_name="UAV Operations Center"
        ))

        # Collect image paths
        image_paths = {}
        for r in results:
            name = r.get('scenario_name', '')
            paths = r.get('output_paths', {})
            if '2d' in paths:
                image_paths[name] = paths['2d']

        html_path = str(output_dir / "deconfliction_report.html")
        html_gen.generate_report(results, html_path, image_paths)
        output_paths['html_report'] = html_path
        print(f"  HTML Report: {html_path}")

    # Generate Executive Summary Dashboard
    if create_dashboard and REPORTING_AVAILABLE:
        print("\nGenerating Executive Summary Dashboard...")
        summary_gen = ExecutiveSummaryGenerator(SummaryConfig(
            title="UAV Mission Deconfliction",
            subtitle="Strategic Airspace Safety Analysis"
        ))

        dashboard_path = str(output_dir / "executive_summary.png")
        summary_gen.generate_dashboard(results, dashboard_path)
        output_paths['executive_summary'] = dashboard_path
        print(f"  Executive Summary: {dashboard_path}")

        # Also generate performance page if available
        perf_paths = summary_gen.generate_multi_page_report(
            results,
            str(output_dir),
            prefix="analysis"
        )
        for i, p in enumerate(perf_paths):
            output_paths[f'analysis_page_{i+1}'] = p
            print(f"  Analysis Page {i+1}: {p}")

    # Generate 4D Video (MP4)
    if create_video and VISUALIZER_4D_AVAILABLE:
        print("\nGenerating 4D Visualization Video...")

        # Get first conflict scenario for video, or first scenario
        video_scenario = None
        for r in results:
            if not r.get('result', {}).get('is_clear', True):
                video_scenario = r
                break

        if not video_scenario and results:
            video_scenario = results[0]

        if video_scenario:
            # We need to recreate trajectories
            generator = ScenarioGenerator(safety_buffer=DEFAULT_SAFETY_BUFFER)
            scenarios = generator.get_demo_scenarios()

            # Find matching scenario
            target_name = video_scenario.get('scenario_name', '')
            matching = [s for s in scenarios if s.name == target_name]

            if matching:
                scenario = matching[0]
                primary = Trajectory.from_mission(scenario.primary_mission)
                others = [Trajectory.from_flight(f) for f in scenario.other_flights]

                viz4d = Visualizer4D(VisualizationConfig(
                    animation_fps=30,
                    animation_duration=10.0
                ))

                # Try MP4 first, fallback to GIF
                video_path = str(output_dir / f"{target_name}_4d_video.mp4")
                success = viz4d.create_4d_video(
                    primary, others,
                    result=None,
                    safety_buffer=scenario.safety_buffer,
                    output_path=video_path,
                    title=f"4D Visualization: {target_name}"
                )

                if success:
                    output_paths['4d_video_mp4'] = video_path
                    print(f"  4D Video (MP4): {video_path}")
                else:
                    # Fallback to GIF
                    gif_path = str(output_dir / f"{target_name}_4d_animation.gif")
                    viz4d.create_4d_animation(
                        primary, others,
                        result=None,
                        safety_buffer=scenario.safety_buffer,
                        output_path=gif_path,
                        title=f"4D Animation: {target_name}"
                    )
                    output_paths['4d_animation_gif'] = gif_path
                    print(f"  4D Animation (GIF): {gif_path}")

                # Also generate static 4D views
                static_path = str(output_dir / f"{target_name}_4d_static.png")
                viz4d.plot_4d_trajectories(
                    primary, others,
                    result=None,
                    output_path=static_path,
                    title=f"4D Trajectory View: {target_name}"
                )
                output_paths['4d_static'] = static_path
                print(f"  4D Static View: {static_path}")

                # Heatmap
                heatmap_path = str(output_dir / f"{target_name}_proximity_heatmap.png")
                viz4d.plot_proximity_heatmap(
                    primary, others,
                    safety_buffer=scenario.safety_buffer,
                    output_path=heatmap_path
                )
                output_paths['proximity_heatmap'] = heatmap_path
                print(f"  Proximity Heatmap: {heatmap_path}")

    print(f"\n  Total outputs generated: {len(output_paths)}")
    return output_paths


def run_full_presentation(
    output_dir: str = OUTPUT_DIR,
    verbose: bool = False
) -> Dict[str, Any]:
    """
    Run demo and generate all presentation outputs.

    This creates:
    - All standard visualizations (2D, 3D, GIF)
    - HTML report
    - Executive summary dashboard
    - 4D video (MP4)
    - Proximity heatmaps

    Returns:
        Complete results with all output paths
    """
    print_header("UAV Deconfliction - Full Presentation Mode")

    # Run standard demo first
    results = run_demo(quick=False, output_dir=output_dir, verbose=verbose)

    # Generate professional outputs
    presentation_outputs = generate_presentation_outputs(
        results,
        output_dir,
        create_video=True,
        create_html=True,
        create_dashboard=True
    )

    # Summary
    print_header("Presentation Generation Complete")
    print(f"\nGenerated outputs in: {output_dir}/")
    print("\nOutput files:")
    for key, path in presentation_outputs.items():
        print(f"  - {key}: {Path(path).name}")

    return {
        'results': results,
        'presentation_outputs': presentation_outputs
    }


def print_optimization_status():
    """Print status of available optimizations."""
    print("\nOptimization Modules Available:")
    print(f"  Advanced Algorithms (hierarchical/caching): {'YES' if ADVANCED_AVAILABLE else 'NO'}")
    print(f"  Parallel Processing: {'YES' if PARALLEL_AVAILABLE else 'NO'}")
    print(f"  Spatial Indexing: {'YES' if SPATIAL_AVAILABLE else 'NO'}")
    if PARALLEL_AVAILABLE:
        print(f"  Optimal Workers: {get_optimal_workers()}")


def run_optimized_demo(
    parallel: bool = False,
    hierarchical: bool = False,
    cached: bool = False,
    spatial: bool = False,
    workers: int = None,
    output_dir: str = OUTPUT_DIR,
    verbose: bool = False,
    quick: bool = False
):
    """Run demo with advanced optimizations enabled."""
    print_header("UAV Strategic Deconfliction - Optimized Mode")

    optimizations = []
    if parallel:
        optimizations.append("Parallel Processing")
    if hierarchical:
        optimizations.append("Hierarchical Checking")
    if cached:
        optimizations.append("Incremental Caching")
    if spatial:
        optimizations.append("Spatial Indexing")

    if not optimizations:
        optimizations.append("CPA Optimization (default)")

    print(f"\nEnabled Optimizations: {', '.join(optimizations)}")
    print_optimization_status()

    # Create output directory
    Path(output_dir).mkdir(parents=True, exist_ok=True)

    # Initialize the appropriate detector
    if hierarchical and ADVANCED_AVAILABLE:
        print("\nUsing: HierarchicalConflictDetector")
        from src.core.advanced_algorithms import HierarchicalConflictDetector, HierarchicalConfig
        config = HierarchicalConfig(fine_spatial_margin=DEFAULT_SAFETY_BUFFER)
        detector = HierarchicalConflictDetector(
            safety_buffer=DEFAULT_SAFETY_BUFFER,
            config=config
        )
    elif cached and ADVANCED_AVAILABLE:
        print("\nUsing: IncrementalConflictDetector")
        from src.core.advanced_algorithms import IncrementalConflictDetector
        detector = IncrementalConflictDetector(
            safety_buffer=DEFAULT_SAFETY_BUFFER,
            time_resolution=DEFAULT_TIME_RESOLUTION
        )
    elif parallel and PARALLEL_AVAILABLE:
        print("\nUsing: ParallelConflictDetector")
        num_workers = workers if workers else get_optimal_workers()
        config = ParallelConfig(max_workers=num_workers)
        detector = ParallelConflictDetector(
            safety_buffer=DEFAULT_SAFETY_BUFFER,
            time_resolution=DEFAULT_TIME_RESOLUTION,
            config=config
        )
        print(f"  Workers: {num_workers}")
    else:
        print("\nUsing: Standard ConflictDetector with CPA optimization")
        from src.core.conflict_detection import ConflictDetector
        detector = ConflictDetector(
            safety_buffer=DEFAULT_SAFETY_BUFFER,
            time_resolution=DEFAULT_TIME_RESOLUTION,
            use_cpa_optimization=True
        )

    # Generate scenarios
    generator = ScenarioGenerator(safety_buffer=DEFAULT_SAFETY_BUFFER)
    scenarios = generator.get_demo_scenarios()

    print(f"\nRunning {len(scenarios)} demo scenarios...")

    results = []
    passed_count = 0
    total_time_ms = 0.0

    for scenario in scenarios:
        print_header(f"Scenario: {scenario.name}", "-")

        # Convert to trajectories
        primary = Trajectory.from_mission(scenario.primary_mission)
        others = [Trajectory.from_flight(f) for f in scenario.other_flights]

        # Run detection
        import time
        start = time.perf_counter()
        conflicts, metrics = detector.detect_conflicts(primary, others)
        elapsed_ms = (time.perf_counter() - start) * 1000
        total_time_ms += elapsed_ms

        # Build result
        from src.core.models import DeconflictionStatus
        status = DeconflictionStatus.CLEAR if len(conflicts) == 0 else DeconflictionStatus.CONFLICT

        result = DeconflictionResult(
            status=status,
            conflicts=conflicts,
            checked_flights=len(others),
            safety_buffer=DEFAULT_SAFETY_BUFFER,
            performance=metrics
        )

        # Verify
        passed = (scenario.expected_clear == result.is_clear)
        if passed:
            passed_count += 1

        print_result(result, scenario.name, verbose=verbose)
        expected = "CLEAR" if scenario.expected_clear else "CONFLICT"
        actual = result.status.value
        print(f"  Expected: {expected} | Actual: {actual} | {'PASS' if passed else 'FAIL'}")

        # Visualizations
        if not quick:
            output_paths = visualize_scenario(
                scenario_name=scenario.name,
                primary=primary,
                others=others,
                result=result,
                output_dir=output_dir,
                create_2d=True,
                create_3d=True,
                create_animation=False,
                safety_buffer=scenario.safety_buffer
            )

        results.append({
            "scenario_name": scenario.name,
            "passed": passed,
            "time_ms": elapsed_ms,
            "conflicts": len(conflicts)
        })

    # Summary
    print_header("Optimized Demo Summary")
    print(f"Total scenarios: {len(scenarios)}")
    print(f"Passed: {passed_count}/{len(scenarios)}")
    print(f"Total processing time: {total_time_ms:.2f}ms")
    print(f"Average per scenario: {total_time_ms/len(scenarios):.2f}ms")

    if hasattr(detector, '_metrics') and hasattr(detector._metrics, 'parallel_efficiency'):
        print(f"Parallel efficiency: {detector._metrics.parallel_efficiency:.1f}%")

    if cached and ADVANCED_AVAILABLE and hasattr(detector, 'get_cache_stats'):
        stats = detector.get_cache_stats()
        print(f"Cache hit rate: {stats['hit_rate']:.1f}%")

    return results


def main():
    """Main entry point."""
    parser = argparse.ArgumentParser(
        description="UAV Strategic Deconfliction System Demo",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
Optimization Flags:
  --parallel      Use ProcessPool for multi-core conflict detection
  --hierarchical  Use coarse-to-fine checking (70-90% region reduction)
  --cached        Use LRU cache for incremental updates
  --spatial       Use KD-Tree spatial indexing
  --optimized     Enable ALL optimizations

Examples:
  python main.py --optimized --verbose       Full optimizations with metrics
  python main.py --parallel --workers 8      Parallel with 8 workers
  python main.py --hierarchical --benchmark  Benchmark hierarchical checking
        """
    )
    parser.add_argument(
        "--quick", "-q",
        action="store_true",
        help="Quick demo mode (skip animations)"
    )
    parser.add_argument(
        "--all", "-a",
        action="store_true",
        help="Run all scenarios (not just demo subset)"
    )
    parser.add_argument(
        "--example", "-e",
        action="store_true",
        help="Show API usage example"
    )
    parser.add_argument(
        "--benchmark", "-b",
        action="store_true",
        help="Run performance benchmarks comparing standard vs CPA-optimized"
    )
    parser.add_argument(
        "--verbose", "-v",
        action="store_true",
        help="Show detailed performance metrics for each scenario"
    )
    parser.add_argument(
        "--output", "-o",
        type=str,
        default=OUTPUT_DIR,
        help=f"Output directory (default: {OUTPUT_DIR})"
    )

    # Advanced optimization flags
    parser.add_argument(
        "--parallel", "-p",
        action="store_true",
        help="Enable parallel processing with ProcessPool"
    )
    parser.add_argument(
        "--hierarchical", "-H",
        action="store_true",
        help="Enable hierarchical coarse-to-fine checking"
    )
    parser.add_argument(
        "--cached", "-c",
        action="store_true",
        help="Enable incremental caching with LRU eviction"
    )
    parser.add_argument(
        "--spatial", "-s",
        action="store_true",
        help="Enable KD-Tree spatial indexing"
    )
    parser.add_argument(
        "--optimized", "-O",
        action="store_true",
        help="Enable ALL optimization strategies"
    )
    parser.add_argument(
        "--workers", "-w",
        type=int,
        default=None,
        help="Number of parallel workers (default: auto-detect)"
    )
    parser.add_argument(
        "--status",
        action="store_true",
        help="Show optimization module status and exit"
    )
    parser.add_argument(
        "--presentation", "-P",
        action="store_true",
        help="Generate full presentation outputs (HTML report, executive summary, MP4 video)"
    )
    parser.add_argument(
        "--video",
        action="store_true",
        help="Generate 4D MP4 video output"
    )
    parser.add_argument(
        "--html-report",
        action="store_true",
        help="Generate HTML report with embedded visualizations"
    )

    args = parser.parse_args()

    # Handle --optimized flag
    if args.optimized:
        args.parallel = True
        args.hierarchical = True
        args.cached = True
        args.spatial = True

    # Check if any optimization is enabled
    any_optimization = args.parallel or args.hierarchical or args.cached or args.spatial

    if args.status:
        print_optimization_status()
    elif args.presentation:
        run_full_presentation(output_dir=args.output, verbose=args.verbose)
    elif args.benchmark:
        run_benchmark()
    elif args.example:
        run_example_api_usage()
    elif args.all:
        run_all_scenarios(output_dir=args.output)
    elif any_optimization:
        run_optimized_demo(
            parallel=args.parallel,
            hierarchical=args.hierarchical,
            cached=args.cached,
            spatial=args.spatial,
            workers=args.workers,
            output_dir=args.output,
            verbose=args.verbose,
            quick=args.quick
        )
    else:
        run_demo(quick=args.quick, output_dir=args.output, verbose=args.verbose)

    print("\nDemo complete!")


if __name__ == "__main__":
    main()
