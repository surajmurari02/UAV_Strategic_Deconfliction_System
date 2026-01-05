"""
Benchmark Visualization Module.

Generates visual charts comparing performance of different
optimization strategies in the UAV Deconfliction System.
"""

from __future__ import annotations

import time
from dataclasses import dataclass
from pathlib import Path
from typing import List, Dict, Any, Optional, Tuple

import numpy as np
import matplotlib.pyplot as plt
from matplotlib.patches import Patch

from src.core.trajectory import Trajectory
from src.core.conflict_detection import ConflictDetector
from src.simulation.scenario_generator import ScenarioGenerator


@dataclass
class BenchmarkResult:
    """Result of a single benchmark run."""
    name: str
    scenario: str
    execution_time_ms: float
    conflicts_found: int
    segments_checked: int
    segments_pruned: int
    pruning_efficiency: float


def run_benchmarks(num_runs: int = 5) -> List[BenchmarkResult]:
    """
    Run benchmarks comparing different configurations.

    Args:
        num_runs: Number of runs per scenario for averaging

    Returns:
        List of benchmark results
    """
    results = []

    # Get scenarios
    generator = ScenarioGenerator(safety_buffer=10.0)
    scenarios = generator.get_demo_scenarios()

    # Test configurations
    configs = [
        ("Standard", {"use_cpa_optimization": False}),
        ("CPA Optimized", {"use_cpa_optimization": True}),
    ]

    print("Running benchmarks...")

    for scenario in scenarios:
        primary = Trajectory.from_mission(scenario.primary_mission)
        others = [Trajectory.from_flight(f) for f in scenario.other_flights]

        for config_name, config_opts in configs:
            times = []
            last_result = None

            for _ in range(num_runs):
                detector = ConflictDetector(
                    safety_buffer=10.0,
                    time_resolution=0.1,
                    **config_opts
                )

                start = time.perf_counter()
                conflicts, metrics = detector.detect_conflicts(primary, others)
                elapsed = (time.perf_counter() - start) * 1000

                times.append(elapsed)
                last_result = (conflicts, metrics)

            avg_time = np.mean(times)
            conflicts, metrics = last_result

            results.append(BenchmarkResult(
                name=config_name,
                scenario=scenario.name,
                execution_time_ms=avg_time,
                conflicts_found=len(conflicts),
                segments_checked=metrics.segments_checked,
                segments_pruned=metrics.segments_pruned,
                pruning_efficiency=metrics.pruning_efficiency
            ))

            print(f"  {scenario.name} - {config_name}: {avg_time:.2f}ms")

    return results


def create_benchmark_charts(
    results: List[BenchmarkResult],
    output_dir: str = "output"
) -> Dict[str, str]:
    """
    Create visual benchmark comparison charts.

    Args:
        results: List of benchmark results
        output_dir: Directory for output files

    Returns:
        Dictionary of output file paths
    """
    output_paths = {}
    output_dir = Path(output_dir)
    output_dir.mkdir(parents=True, exist_ok=True)

    # Organize results by scenario and config
    scenarios = list(set(r.scenario for r in results))
    configs = list(set(r.name for r in results))

    # Color scheme
    colors = {
        "Standard": "#e74c3c",
        "CPA Optimized": "#27ae60",
    }

    # =========================================================================
    # Chart 1: Execution Time Comparison
    # =========================================================================
    fig, ax = plt.subplots(figsize=(12, 6))

    x = np.arange(len(scenarios))
    width = 0.35

    for i, config in enumerate(configs):
        times = [
            next(r.execution_time_ms for r in results
                 if r.scenario == s and r.name == config)
            for s in scenarios
        ]
        offset = width * (i - 0.5)
        bars = ax.bar(x + offset, times, width, label=config,
                      color=colors.get(config, f'C{i}'))

        # Add value labels
        for bar, val in zip(bars, times):
            ax.annotate(f'{val:.1f}ms',
                        xy=(bar.get_x() + bar.get_width() / 2, bar.get_height()),
                        xytext=(0, 3), textcoords="offset points",
                        ha='center', va='bottom', fontsize=8)

    ax.set_xlabel('Scenario', fontsize=12)
    ax.set_ylabel('Execution Time (ms)', fontsize=12)
    ax.set_title('Benchmark: Execution Time Comparison', fontsize=14, fontweight='bold')
    ax.set_xticks(x)
    ax.set_xticklabels([s.replace(' ', '\n') for s in scenarios], fontsize=9)
    ax.legend()
    ax.grid(axis='y', alpha=0.3)

    path1 = str(output_dir / "benchmark_execution_time.png")
    fig.savefig(path1, dpi=150, bbox_inches='tight')
    plt.close(fig)
    output_paths['execution_time'] = path1

    # =========================================================================
    # Chart 2: Pruning Efficiency
    # =========================================================================
    fig, ax = plt.subplots(figsize=(12, 6))

    cpa_results = [r for r in results if r.name == "CPA Optimized"]

    scenarios_sorted = sorted(cpa_results, key=lambda r: r.pruning_efficiency, reverse=True)
    scenario_names = [r.scenario for r in scenarios_sorted]
    efficiencies = [r.pruning_efficiency for r in scenarios_sorted]

    colors_eff = ['#27ae60' if e > 50 else '#f39c12' if e > 0 else '#e74c3c'
                  for e in efficiencies]

    bars = ax.barh(scenario_names, efficiencies, color=colors_eff)

    for bar, val in zip(bars, efficiencies):
        ax.annotate(f'{val:.0f}%',
                    xy=(bar.get_width(), bar.get_y() + bar.get_height() / 2),
                    xytext=(5, 0), textcoords="offset points",
                    ha='left', va='center', fontsize=10, fontweight='bold')

    ax.set_xlabel('Pruning Efficiency (%)', fontsize=12)
    ax.set_title('CPA Optimization: Pruning Efficiency by Scenario',
                 fontsize=14, fontweight='bold')
    ax.set_xlim(0, 110)
    ax.axvline(x=50, color='gray', linestyle='--', alpha=0.5, label='50% threshold')

    # Legend
    legend_elements = [
        Patch(facecolor='#27ae60', label='High (>50%)'),
        Patch(facecolor='#f39c12', label='Medium (1-50%)'),
        Patch(facecolor='#e74c3c', label='None (0%)')
    ]
    ax.legend(handles=legend_elements, loc='lower right')

    path2 = str(output_dir / "benchmark_pruning_efficiency.png")
    fig.savefig(path2, dpi=150, bbox_inches='tight')
    plt.close(fig)
    output_paths['pruning_efficiency'] = path2

    # =========================================================================
    # Chart 3: Speedup Factor
    # =========================================================================
    fig, ax = plt.subplots(figsize=(10, 6))

    speedups = []
    scenario_labels = []

    for scenario in scenarios:
        std_time = next(r.execution_time_ms for r in results
                        if r.scenario == scenario and r.name == "Standard")
        cpa_time = next(r.execution_time_ms for r in results
                        if r.scenario == scenario and r.name == "CPA Optimized")

        if cpa_time > 0:
            speedup = std_time / cpa_time
            speedups.append(speedup)
            scenario_labels.append(scenario)

    colors_speedup = ['#27ae60' if s > 1 else '#e74c3c' for s in speedups]

    bars = ax.bar(scenario_labels, speedups, color=colors_speedup)

    for bar, val in zip(bars, speedups):
        ax.annotate(f'{val:.1f}x',
                    xy=(bar.get_x() + bar.get_width() / 2, bar.get_height()),
                    xytext=(0, 3), textcoords="offset points",
                    ha='center', va='bottom', fontsize=10, fontweight='bold')

    ax.axhline(y=1.0, color='gray', linestyle='--', alpha=0.7, label='Baseline (1x)')
    ax.set_xlabel('Scenario', fontsize=12)
    ax.set_ylabel('Speedup Factor', fontsize=12)
    ax.set_title('CPA Optimization: Speedup vs Standard',
                 fontsize=14, fontweight='bold')
    ax.set_xticklabels([s.replace(' ', '\n') for s in scenario_labels],
                       fontsize=9, rotation=0)
    ax.legend()

    path3 = str(output_dir / "benchmark_speedup.png")
    fig.savefig(path3, dpi=150, bbox_inches='tight')
    plt.close(fig)
    output_paths['speedup'] = path3

    # =========================================================================
    # Chart 4: Summary Dashboard
    # =========================================================================
    fig = plt.figure(figsize=(14, 10))
    fig.suptitle('UAV Deconfliction System - Performance Dashboard',
                 fontsize=16, fontweight='bold', y=0.98)

    # Subplot 1: Execution times
    ax1 = fig.add_subplot(2, 2, 1)
    for i, config in enumerate(configs):
        times = [next(r.execution_time_ms for r in results
                      if r.scenario == s and r.name == config) for s in scenarios]
        ax1.plot(scenarios, times, 'o-', label=config,
                 color=colors.get(config, f'C{i}'), linewidth=2, markersize=8)

    ax1.set_xlabel('Scenario')
    ax1.set_ylabel('Time (ms)')
    ax1.set_title('Execution Time')
    ax1.legend()
    ax1.tick_params(axis='x', rotation=45)
    ax1.grid(alpha=0.3)

    # Subplot 2: Pruning efficiency pie chart
    ax2 = fig.add_subplot(2, 2, 2)
    high_eff = sum(1 for r in cpa_results if r.pruning_efficiency > 50)
    med_eff = sum(1 for r in cpa_results if 0 < r.pruning_efficiency <= 50)
    no_eff = sum(1 for r in cpa_results if r.pruning_efficiency == 0)

    sizes = [high_eff, med_eff, no_eff]
    labels = [f'High Efficiency\n({high_eff})',
              f'Medium Efficiency\n({med_eff})',
              f'No Pruning\n({no_eff})']
    pie_colors = ['#27ae60', '#f39c12', '#e74c3c']

    ax2.pie(sizes, labels=labels, colors=pie_colors, autopct='%1.0f%%',
            startangle=90, explode=(0.05, 0, 0))
    ax2.set_title('CPA Pruning Effectiveness')

    # Subplot 3: Speedup bars
    ax3 = fig.add_subplot(2, 2, 3)
    ax3.bar(scenario_labels, speedups, color=colors_speedup)
    ax3.axhline(y=1.0, color='gray', linestyle='--', alpha=0.7)
    ax3.set_xlabel('Scenario')
    ax3.set_ylabel('Speedup')
    ax3.set_title('Speedup Factor (CPA vs Standard)')
    ax3.tick_params(axis='x', rotation=45)

    # Subplot 4: Summary stats
    ax4 = fig.add_subplot(2, 2, 4)
    ax4.axis('off')

    avg_speedup = np.mean(speedups) if speedups else 1.0
    max_speedup = max(speedups) if speedups else 1.0
    avg_efficiency = np.mean([r.pruning_efficiency for r in cpa_results])

    summary_text = f"""
    Performance Summary
    ═══════════════════════════════

    Total Scenarios Tested:  {len(scenarios)}

    CPA Optimization Results:
    ─────────────────────────
    • Average Speedup:       {avg_speedup:.2f}x
    • Maximum Speedup:       {max_speedup:.2f}x
    • Avg Pruning Efficiency: {avg_efficiency:.1f}%

    Recommendation:
    ─────────────────────────
    {'✓ CPA Optimization provides significant benefits' if avg_speedup > 1.2 else '• CPA Optimization provides moderate benefits'}
    """

    ax4.text(0.1, 0.5, summary_text, transform=ax4.transAxes,
             fontsize=11, verticalalignment='center',
             fontfamily='monospace',
             bbox=dict(boxstyle='round', facecolor='#f0f9ff', alpha=0.8))

    plt.tight_layout(rect=[0, 0, 1, 0.96])

    path4 = str(output_dir / "benchmark_dashboard.png")
    fig.savefig(path4, dpi=150, bbox_inches='tight')
    plt.close(fig)
    output_paths['dashboard'] = path4

    return output_paths


def run_and_visualize_benchmarks(output_dir: str = "output") -> Dict[str, str]:
    """
    Run benchmarks and create visualizations.

    Args:
        output_dir: Output directory for charts

    Returns:
        Dictionary of generated file paths
    """
    print("=" * 60)
    print("  UAV Deconfliction System - Performance Benchmark")
    print("=" * 60)

    results = run_benchmarks(num_runs=3)

    print("\nGenerating visualization charts...")
    output_paths = create_benchmark_charts(results, output_dir)

    print("\nBenchmark charts generated:")
    for name, path in output_paths.items():
        print(f"  • {name}: {path}")

    return output_paths


if __name__ == "__main__":
    run_and_visualize_benchmarks()
