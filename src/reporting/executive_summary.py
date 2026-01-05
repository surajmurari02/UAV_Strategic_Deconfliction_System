"""
Executive Summary Generator for UAV Deconfliction System.

Creates professional dashboard-style summary images suitable for
presentations, reports, and stakeholder briefings.
"""

from __future__ import annotations

from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
from typing import List, Dict, Any, Optional, Tuple

import numpy as np

try:
    import matplotlib.pyplot as plt
    import matplotlib.patches as patches
    from matplotlib.gridspec import GridSpec
    MATPLOTLIB_AVAILABLE = True
except ImportError:
    MATPLOTLIB_AVAILABLE = False


@dataclass
class SummaryConfig:
    """Configuration for executive summary generation."""
    figsize: Tuple[int, int] = (16, 10)
    dpi: int = 150
    title: str = "UAV Deconfliction Analysis"
    subtitle: str = "Mission Safety Assessment"
    primary_color: str = "#1e40af"
    success_color: str = "#16a34a"
    danger_color: str = "#dc2626"
    neutral_color: str = "#64748b"
    background_color: str = "#f8fafc"


class ExecutiveSummaryGenerator:
    """
    Generate professional executive summary dashboards.

    Creates a single-page visual summary including:
    - Overall status indicator (CLEAR/CONFLICT)
    - Key metrics (scenarios, conflicts, performance)
    - Scenario breakdown chart
    - Timeline visualization
    - Recommendations section
    """

    def __init__(self, config: Optional[SummaryConfig] = None):
        if not MATPLOTLIB_AVAILABLE:
            raise ImportError("matplotlib is required for executive summary generation")
        self.config = config or SummaryConfig()

    def generate_dashboard(
        self,
        results: List[Dict[str, Any]],
        output_path: str,
        title: Optional[str] = None
    ) -> str:
        """
        Generate executive dashboard image.

        Args:
            results: List of scenario results
            output_path: Path to save the PNG file
            title: Optional custom title

        Returns:
            Path to the generated image
        """
        fig = plt.figure(figsize=self.config.figsize, facecolor='white')
        gs = GridSpec(3, 3, figure=fig, hspace=0.3, wspace=0.3)

        # Calculate stats
        total = len(results)
        passed = sum(1 for r in results if r.get('passed', False))
        conflicts = sum(1 for r in results if not r.get('result', {}).get('is_clear', True))
        clear = total - conflicts

        # Header section
        ax_header = fig.add_subplot(gs[0, :])
        self._draw_header(ax_header, title or self.config.title, total, passed)

        # Status indicator
        ax_status = fig.add_subplot(gs[1, 0])
        self._draw_status_indicator(ax_status, conflicts == 0)

        # Metrics cards
        ax_metrics = fig.add_subplot(gs[1, 1])
        self._draw_metrics(ax_metrics, total, passed, conflicts)

        # Pie chart
        ax_pie = fig.add_subplot(gs[1, 2])
        self._draw_breakdown_chart(ax_pie, clear, conflicts)

        # Scenario timeline
        ax_timeline = fig.add_subplot(gs[2, :2])
        self._draw_scenario_timeline(ax_timeline, results)

        # Recommendations
        ax_recs = fig.add_subplot(gs[2, 2])
        self._draw_recommendations(ax_recs, results)

        # Save
        Path(output_path).parent.mkdir(parents=True, exist_ok=True)
        fig.savefig(output_path, dpi=self.config.dpi, bbox_inches='tight',
                    facecolor='white', edgecolor='none')
        plt.close(fig)

        return output_path

    def _draw_header(self, ax: plt.Axes, title: str, total: int, passed: int):
        """Draw the header section."""
        ax.set_xlim(0, 10)
        ax.set_ylim(0, 2)
        ax.axis('off')

        # Background
        rect = patches.FancyBboxPatch(
            (0, 0), 10, 2,
            boxstyle="round,pad=0.02,rounding_size=0.1",
            facecolor=self.config.primary_color,
            edgecolor='none'
        )
        ax.add_patch(rect)

        # Title
        ax.text(0.5, 1.3, title, fontsize=24, fontweight='bold',
                color='white', ha='left', va='center')

        # Subtitle with timestamp
        timestamp = datetime.now().strftime("%Y-%m-%d %H:%M")
        ax.text(0.5, 0.7, f"{self.config.subtitle} | Generated: {timestamp}",
                fontsize=12, color='#93c5fd', ha='left', va='center')

        # Pass rate on right
        rate = (passed / total * 100) if total > 0 else 0
        ax.text(9.5, 1.0, f"{rate:.0f}%", fontsize=32, fontweight='bold',
                color='white', ha='right', va='center')
        ax.text(9.5, 0.4, "Pass Rate", fontsize=10, color='#93c5fd',
                ha='right', va='center')

    def _draw_status_indicator(self, ax: plt.Axes, is_clear: bool):
        """Draw the main status indicator."""
        ax.set_xlim(0, 10)
        ax.set_ylim(0, 10)
        ax.axis('off')

        # Background card
        rect = patches.FancyBboxPatch(
            (0.5, 0.5), 9, 9,
            boxstyle="round,pad=0.02,rounding_size=0.3",
            facecolor='white',
            edgecolor='#e2e8f0',
            linewidth=2
        )
        ax.add_patch(rect)

        # Status circle
        color = self.config.success_color if is_clear else self.config.danger_color
        circle = plt.Circle((5, 5.5), 2.5, color=color, alpha=0.15)
        ax.add_patch(circle)
        circle2 = plt.Circle((5, 5.5), 2, color=color)
        ax.add_patch(circle2)

        # Checkmark or X
        if is_clear:
            ax.plot([4, 4.8, 6.2], [5.5, 4.3, 6.7], color='white',
                    linewidth=4, solid_capstyle='round')
        else:
            ax.plot([4, 6], [6.5, 4.5], color='white', linewidth=4)
            ax.plot([4, 6], [4.5, 6.5], color='white', linewidth=4)

        # Status text
        status_text = "CLEAR" if is_clear else "CONFLICT"
        ax.text(5, 2, status_text, fontsize=18, fontweight='bold',
                color=color, ha='center', va='center')
        ax.text(5, 1, "Overall Status", fontsize=10,
                color=self.config.neutral_color, ha='center', va='center')

    def _draw_metrics(self, ax: plt.Axes, total: int, passed: int, conflicts: int):
        """Draw metrics cards."""
        ax.set_xlim(0, 10)
        ax.set_ylim(0, 10)
        ax.axis('off')

        metrics = [
            (total, "Scenarios", self.config.primary_color),
            (passed, "Passed", self.config.success_color),
            (conflicts, "Conflicts", self.config.danger_color if conflicts > 0 else self.config.neutral_color),
        ]

        for i, (value, label, color) in enumerate(metrics):
            y = 8 - i * 3

            # Card background
            rect = patches.FancyBboxPatch(
                (0.5, y - 1), 9, 2.5,
                boxstyle="round,pad=0.02,rounding_size=0.2",
                facecolor='white',
                edgecolor='#e2e8f0',
                linewidth=1
            )
            ax.add_patch(rect)

            # Color indicator
            indicator = patches.Rectangle((0.5, y - 1), 0.3, 2.5, color=color)
            ax.add_patch(indicator)

            # Value and label
            ax.text(2, y + 0.3, str(value), fontsize=24, fontweight='bold',
                    color=color, ha='left', va='center')
            ax.text(2, y - 0.5, label, fontsize=11,
                    color=self.config.neutral_color, ha='left', va='center')

    def _draw_breakdown_chart(self, ax: plt.Axes, clear: int, conflicts: int):
        """Draw the scenario breakdown pie chart."""
        if clear + conflicts == 0:
            ax.axis('off')
            ax.text(0.5, 0.5, "No Data", ha='center', va='center')
            return

        sizes = [clear, conflicts]
        colors = [self.config.success_color, self.config.danger_color]
        labels = ['Clear', 'Conflict']
        explode = (0, 0.05) if conflicts > 0 else (0, 0)

        wedges, texts, autotexts = ax.pie(
            sizes, explode=explode, labels=labels, colors=colors,
            autopct='%1.0f%%', startangle=90,
            textprops={'fontsize': 11, 'fontweight': 'bold'}
        )

        for autotext in autotexts:
            autotext.set_color('white')

        ax.set_title("Scenario Breakdown", fontsize=12, fontweight='bold',
                     color=self.config.primary_color, pad=10)

    def _draw_scenario_timeline(self, ax: plt.Axes, results: List[Dict[str, Any]]):
        """Draw scenario results as a timeline."""
        ax.set_xlim(-0.5, len(results) - 0.5)
        ax.set_ylim(-0.5, 1.5)

        for i, result in enumerate(results):
            is_clear = result.get('result', {}).get('is_clear', True)
            passed = result.get('passed', False)

            color = self.config.success_color if is_clear else self.config.danger_color
            marker = 'o' if passed else 's'

            ax.scatter(i, 0.5, s=300, c=color, marker=marker, edgecolors='white',
                       linewidths=2, zorder=3)

            # Scenario name (rotated)
            name = result.get('scenario_name', f'S{i+1}')
            short_name = name[:15] + '...' if len(name) > 15 else name
            ax.text(i, -0.1, short_name, fontsize=8, ha='center', va='top',
                    rotation=45, color=self.config.neutral_color)

        # Legend
        ax.scatter([], [], c=self.config.success_color, s=100, label='Clear')
        ax.scatter([], [], c=self.config.danger_color, s=100, label='Conflict')
        ax.legend(loc='upper right', framealpha=0.9)

        ax.set_title("Scenario Results Timeline", fontsize=12, fontweight='bold',
                     color=self.config.primary_color, pad=10)
        ax.set_yticks([])
        ax.spines['top'].set_visible(False)
        ax.spines['right'].set_visible(False)
        ax.spines['left'].set_visible(False)

    def _draw_recommendations(self, ax: plt.Axes, results: List[Dict[str, Any]]):
        """Draw recommendations section."""
        ax.set_xlim(0, 10)
        ax.set_ylim(0, 10)
        ax.axis('off')

        # Background
        rect = patches.FancyBboxPatch(
            (0.5, 0.5), 9, 9,
            boxstyle="round,pad=0.02,rounding_size=0.3",
            facecolor='#fffbeb',
            edgecolor='#fbbf24',
            linewidth=1
        )
        ax.add_patch(rect)

        ax.text(5, 9, "Recommendations", fontsize=12, fontweight='bold',
                color='#b45309', ha='center', va='center')

        # Generate recommendations based on results
        conflicts = [r for r in results if not r.get('result', {}).get('is_clear', True)]

        recommendations = []
        if len(conflicts) == 0:
            recommendations = [
                "All missions cleared for execution",
                "Continue standard monitoring",
                "No route modifications needed"
            ]
        else:
            recommendations = [
                f"Review {len(conflicts)} conflict scenario(s)",
                "Consider route modifications",
                "Verify temporal separation",
                "Check altitude deconfliction"
            ]

        for i, rec in enumerate(recommendations[:4]):
            y = 7.5 - i * 1.5
            ax.text(1, y, f"  {rec}", fontsize=9,
                    color='#92400e', ha='left', va='center')
            ax.plot([0.8, 0.8], [y - 0.3, y + 0.3], color='#f59e0b', linewidth=3)

    def generate_multi_page_report(
        self,
        results: List[Dict[str, Any]],
        output_dir: str,
        prefix: str = "report"
    ) -> List[str]:
        """
        Generate multiple report pages for detailed analysis.

        Returns:
            List of generated file paths
        """
        output_dir = Path(output_dir)
        output_dir.mkdir(parents=True, exist_ok=True)

        paths = []

        # Page 1: Executive Summary
        path1 = str(output_dir / f"{prefix}_executive_summary.png")
        self.generate_dashboard(results, path1)
        paths.append(path1)

        # Page 2: Detailed Metrics (if we have performance data)
        has_perf = any(r.get('result', {}).get('performance') for r in results)
        if has_perf:
            path2 = str(output_dir / f"{prefix}_performance_metrics.png")
            self._generate_performance_page(results, path2)
            paths.append(path2)

        return paths

    def _generate_performance_page(
        self,
        results: List[Dict[str, Any]],
        output_path: str
    ):
        """Generate a performance-focused analysis page."""
        fig, axes = plt.subplots(2, 2, figsize=self.config.figsize)
        fig.suptitle("Performance Analysis", fontsize=16, fontweight='bold',
                     color=self.config.primary_color)

        # Extract performance data
        names = []
        times = []
        speedups = []

        for r in results:
            perf = r.get('result', {}).get('performance', {})
            if perf:
                names.append(r.get('scenario_name', 'Unknown')[:10])
                times.append(perf.get('execution_time_ms', 0))
                speedups.append(perf.get('speedup_factor', 1.0))

        if not names:
            plt.close(fig)
            return

        # Execution times bar chart
        axes[0, 0].barh(names, times, color=self.config.primary_color)
        axes[0, 0].set_xlabel("Time (ms)")
        axes[0, 0].set_title("Execution Time per Scenario")

        # Speedup factors
        colors = [self.config.success_color if s > 1 else self.config.neutral_color for s in speedups]
        axes[0, 1].barh(names, speedups, color=colors)
        axes[0, 1].axvline(x=1.0, color='red', linestyle='--', alpha=0.5)
        axes[0, 1].set_xlabel("Speedup Factor")
        axes[0, 1].set_title("CPA Optimization Speedup")

        # Summary stats
        axes[1, 0].axis('off')
        stats_text = f"""
        Performance Summary

        Average Execution: {np.mean(times):.2f}ms
        Max Execution: {np.max(times):.2f}ms
        Min Execution: {np.min(times):.2f}ms

        Average Speedup: {np.mean(speedups):.2f}x
        Max Speedup: {np.max(speedups):.2f}x
        """
        axes[1, 0].text(0.1, 0.5, stats_text, fontsize=12, va='center',
                        fontfamily='monospace',
                        bbox=dict(boxstyle='round', facecolor='#f0f9ff'))

        # Efficiency pie
        efficient = sum(1 for s in speedups if s > 5)
        moderate = sum(1 for s in speedups if 1 < s <= 5)
        baseline = sum(1 for s in speedups if s <= 1)

        if efficient + moderate + baseline > 0:
            axes[1, 1].pie(
                [efficient, moderate, baseline],
                labels=['High (>5x)', 'Moderate (1-5x)', 'Baseline'],
                colors=['#22c55e', '#eab308', '#94a3b8'],
                autopct='%1.0f%%'
            )
            axes[1, 1].set_title("Optimization Efficiency Distribution")

        plt.tight_layout()
        fig.savefig(output_path, dpi=self.config.dpi, bbox_inches='tight')
        plt.close(fig)
