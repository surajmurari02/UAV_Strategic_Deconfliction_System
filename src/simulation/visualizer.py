"""
Visualization Module for UAV Deconfliction System.

Provides 2D, 3D, and 4D (animated) visualization capabilities for
drone trajectories and conflict detection results.

Features:
- 2D trajectory plots with conflict highlighting
- 3D spatial visualization with altitude
- 4D animated plots showing drone movement over time
- Export to PNG and GIF formats
"""

from __future__ import annotations

from typing import List, Tuple, Optional, Dict, Any
from pathlib import Path
import math

import matplotlib
matplotlib.use('Agg')  # Use non-interactive backend for Docker
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, FancyArrowPatch
from mpl_toolkits.mplot3d import Axes3D
from mpl_toolkits.mplot3d.art3d import Line3D
import matplotlib.animation as animation
from matplotlib.colors import to_rgba
import numpy as np

from ..core.models import Mission, Flight, ConflictInfo, DeconflictionResult
from ..core.trajectory import Trajectory


# Color scheme
COLORS = {
    'primary': '#2196F3',      # Blue
    'other': ['#4CAF50', '#FF9800', '#9C27B0', '#F44336', '#00BCD4'],  # Green, Orange, Purple, Red, Cyan
    'conflict': '#F44336',      # Red
    'conflict_zone': '#FFCDD2', # Light red
    'waypoint': '#1976D2',      # Dark blue
    'background': '#FAFAFA',    # Light gray
    'grid': '#E0E0E0',          # Gray
}


class TrajectoryVisualizer:
    """
    Visualizes drone trajectories and conflicts.

    Supports 2D plots, 3D plots, and animated 4D visualizations.
    """

    def __init__(
        self,
        figsize: Tuple[float, float] = (12, 10),
        dpi: int = 100,
        safety_buffer: float = 10.0
    ):
        """
        Initialize the visualizer.

        Args:
            figsize: Figure size in inches (width, height)
            dpi: Dots per inch for output
            safety_buffer: Safety buffer to show in visualizations
        """
        self.figsize = figsize
        self.dpi = dpi
        self.safety_buffer = safety_buffer

    def plot_2d(
        self,
        primary: Trajectory,
        others: List[Trajectory],
        conflicts: List[ConflictInfo],
        title: str = "UAV Trajectory Visualization (2D)",
        output_path: Optional[str] = None,
        show_waypoints: bool = True,
        show_conflict_zones: bool = True,
        show_time_labels: bool = True
    ) -> plt.Figure:
        """
        Create a 2D visualization of trajectories and conflicts.

        Args:
            primary: Primary drone trajectory
            others: List of other drone trajectories
            conflicts: List of detected conflicts
            title: Plot title
            output_path: Optional path to save the figure
            show_waypoints: Show waypoint markers
            show_conflict_zones: Show conflict zone circles
            show_time_labels: Show time annotations

        Returns:
            Matplotlib Figure object
        """
        fig, ax = plt.subplots(figsize=self.figsize, dpi=self.dpi)
        ax.set_facecolor(COLORS['background'])

        # Plot other trajectories first (background)
        for i, other in enumerate(others):
            color = COLORS['other'][i % len(COLORS['other'])]
            self._plot_trajectory_2d(
                ax, other, color=color,
                linestyle='--', alpha=0.7,
                label=f"Drone: {other.drone_id}",
                show_waypoints=show_waypoints
            )

        # Plot primary trajectory (foreground)
        self._plot_trajectory_2d(
            ax, primary, color=COLORS['primary'],
            linestyle='-', linewidth=2.5, alpha=1.0,
            label=f"Primary: {primary.drone_id}",
            show_waypoints=show_waypoints
        )

        # Plot conflict zones
        if show_conflict_zones and conflicts:
            for conflict in conflicts:
                self._plot_conflict_zone_2d(ax, conflict, show_time_labels)

        # Configure axes
        ax.set_xlabel('X Position (meters)', fontsize=12)
        ax.set_ylabel('Y Position (meters)', fontsize=12)
        ax.set_title(title, fontsize=14, fontweight='bold')
        ax.legend(loc='upper right', fontsize=10)
        ax.grid(True, linestyle='--', alpha=0.5, color=COLORS['grid'])
        ax.set_aspect('equal', adjustable='box')

        # Add status box
        status = "CONFLICT DETECTED" if conflicts else "CLEAR"
        status_color = COLORS['conflict'] if conflicts else COLORS['other'][0]
        ax.text(
            0.02, 0.98, f"Status: {status}",
            transform=ax.transAxes,
            fontsize=12, fontweight='bold',
            verticalalignment='top',
            color=status_color,
            bbox=dict(boxstyle='round', facecolor='white', alpha=0.8)
        )

        plt.tight_layout()

        if output_path:
            fig.savefig(output_path, dpi=self.dpi, bbox_inches='tight')
            print(f"Saved 2D plot to: {output_path}")

        return fig

    def _plot_trajectory_2d(
        self,
        ax: plt.Axes,
        trajectory: Trajectory,
        color: str,
        linestyle: str = '-',
        linewidth: float = 1.5,
        alpha: float = 1.0,
        label: str = "",
        show_waypoints: bool = True
    ):
        """Plot a single trajectory on 2D axes."""
        # Get waypoint coordinates
        coords = trajectory.get_waypoints_2d()
        if not coords:
            return

        xs, ys = zip(*coords)

        # Plot path
        ax.plot(xs, ys, color=color, linestyle=linestyle,
                linewidth=linewidth, alpha=alpha, label=label)

        if show_waypoints:
            # Plot waypoints
            ax.scatter(xs, ys, color=color, s=50, zorder=5, alpha=alpha)

            # Mark start and end
            ax.scatter([xs[0]], [ys[0]], color=color, s=100,
                      marker='o', zorder=6, edgecolors='white', linewidths=2)
            ax.scatter([xs[-1]], [ys[-1]], color=color, s=100,
                      marker='s', zorder=6, edgecolors='white', linewidths=2)

    def _plot_conflict_zone_2d(
        self,
        ax: plt.Axes,
        conflict: ConflictInfo,
        show_time_label: bool = True
    ):
        """Plot a conflict zone on 2D axes."""
        x, y, z = conflict.conflict_location

        # Draw conflict zone circle
        circle = Circle(
            (x, y), self.safety_buffer,
            fill=True, facecolor=COLORS['conflict_zone'],
            edgecolor=COLORS['conflict'], linewidth=2, alpha=0.5
        )
        ax.add_patch(circle)

        # Mark conflict point
        ax.scatter([x], [y], color=COLORS['conflict'], s=150,
                  marker='X', zorder=10, edgecolors='white', linewidths=2)

        # Add time annotation
        if show_time_label:
            time_str = f"t={conflict.conflict_time_start:.1f}-{conflict.conflict_time_end:.1f}s"
            ax.annotate(
                time_str,
                xy=(x, y),
                xytext=(10, 10),
                textcoords='offset points',
                fontsize=9,
                color=COLORS['conflict'],
                fontweight='bold',
                bbox=dict(boxstyle='round,pad=0.3', facecolor='white', alpha=0.8)
            )

    def plot_3d(
        self,
        primary: Trajectory,
        others: List[Trajectory],
        conflicts: List[ConflictInfo],
        title: str = "UAV Trajectory Visualization (3D)",
        output_path: Optional[str] = None,
        show_waypoints: bool = True,
        show_conflict_zones: bool = True,
        elevation: float = 25,
        azimuth: float = 45
    ) -> plt.Figure:
        """
        Create a 3D visualization of trajectories and conflicts.

        Args:
            primary: Primary drone trajectory
            others: List of other drone trajectories
            conflicts: List of detected conflicts
            title: Plot title
            output_path: Optional path to save the figure
            show_waypoints: Show waypoint markers
            show_conflict_zones: Show conflict spheres
            elevation: Viewing elevation angle
            azimuth: Viewing azimuth angle

        Returns:
            Matplotlib Figure object
        """
        fig = plt.figure(figsize=self.figsize, dpi=self.dpi)
        ax = fig.add_subplot(111, projection='3d')

        # Plot other trajectories
        for i, other in enumerate(others):
            color = COLORS['other'][i % len(COLORS['other'])]
            self._plot_trajectory_3d(
                ax, other, color=color,
                linestyle='--', alpha=0.7,
                label=f"Drone: {other.drone_id}",
                show_waypoints=show_waypoints
            )

        # Plot primary trajectory
        self._plot_trajectory_3d(
            ax, primary, color=COLORS['primary'],
            linestyle='-', linewidth=2.5, alpha=1.0,
            label=f"Primary: {primary.drone_id}",
            show_waypoints=show_waypoints
        )

        # Plot conflict zones as spheres
        if show_conflict_zones and conflicts:
            for conflict in conflicts:
                self._plot_conflict_sphere_3d(ax, conflict)

        # Configure axes
        ax.set_xlabel('X Position (m)', fontsize=11)
        ax.set_ylabel('Y Position (m)', fontsize=11)
        ax.set_zlabel('Altitude (m)', fontsize=11)
        ax.set_title(title, fontsize=14, fontweight='bold')
        ax.legend(loc='upper left', fontsize=9)
        ax.view_init(elev=elevation, azim=azimuth)

        # Add status annotation
        status = "CONFLICT" if conflicts else "CLEAR"
        status_color = COLORS['conflict'] if conflicts else COLORS['other'][0]
        fig.text(
            0.02, 0.98, f"Status: {status}",
            fontsize=12, fontweight='bold',
            verticalalignment='top',
            color=status_color,
            transform=fig.transFigure
        )

        plt.tight_layout()

        if output_path:
            fig.savefig(output_path, dpi=self.dpi, bbox_inches='tight')
            print(f"Saved 3D plot to: {output_path}")

        return fig

    def _plot_trajectory_3d(
        self,
        ax: Axes3D,
        trajectory: Trajectory,
        color: str,
        linestyle: str = '-',
        linewidth: float = 1.5,
        alpha: float = 1.0,
        label: str = "",
        show_waypoints: bool = True
    ):
        """Plot a single trajectory on 3D axes."""
        coords = trajectory.get_waypoints_as_tuples()
        if not coords:
            return

        xs, ys, zs = zip(*coords)

        # Plot path
        ax.plot(xs, ys, zs, color=color, linestyle=linestyle,
                linewidth=linewidth, alpha=alpha, label=label)

        if show_waypoints:
            # Plot waypoints
            ax.scatter(xs, ys, zs, color=color, s=50, alpha=alpha)

            # Mark start (circle) and end (square)
            ax.scatter([xs[0]], [ys[0]], [zs[0]], color=color, s=100,
                      marker='o', edgecolors='white', linewidths=2)
            ax.scatter([xs[-1]], [ys[-1]], [zs[-1]], color=color, s=100,
                      marker='s', edgecolors='white', linewidths=2)

    def _plot_conflict_sphere_3d(self, ax: Axes3D, conflict: ConflictInfo):
        """Plot a conflict zone as a semi-transparent sphere."""
        x, y, z = conflict.conflict_location

        # Create sphere mesh
        u = np.linspace(0, 2 * np.pi, 20)
        v = np.linspace(0, np.pi, 15)
        xs = x + self.safety_buffer * np.outer(np.cos(u), np.sin(v))
        ys = y + self.safety_buffer * np.outer(np.sin(u), np.sin(v))
        zs = z + self.safety_buffer * np.outer(np.ones(np.size(u)), np.cos(v))

        # Plot sphere surface
        ax.plot_surface(xs, ys, zs, color=COLORS['conflict'], alpha=0.2)

        # Mark center point
        ax.scatter([x], [y], [z], color=COLORS['conflict'], s=150, marker='X')

    def create_animation(
        self,
        primary: Trajectory,
        others: List[Trajectory],
        conflicts: List[ConflictInfo],
        title: str = "UAV Trajectory Animation (4D)",
        output_path: Optional[str] = None,
        fps: int = 20,
        duration: Optional[float] = None,
        show_trails: bool = True
    ) -> animation.FuncAnimation:
        """
        Create an animated visualization showing drone movement over time.

        Args:
            primary: Primary drone trajectory
            others: List of other drone trajectories
            conflicts: List of detected conflicts
            title: Animation title
            output_path: Optional path to save as GIF
            fps: Frames per second
            duration: Animation duration (defaults to trajectory duration)
            show_trails: Show trajectory trails behind drones

        Returns:
            Matplotlib FuncAnimation object
        """
        # Determine time range
        all_trajectories = [primary] + others
        t_start = min(t.start_time for t in all_trajectories)
        t_end = max(t.end_time for t in all_trajectories)

        if duration is None:
            duration = t_end - t_start

        num_frames = int(fps * duration)
        times = np.linspace(t_start, t_end, num_frames)

        # Set up figure
        fig, ax = plt.subplots(figsize=self.figsize, dpi=self.dpi)
        ax.set_facecolor(COLORS['background'])

        # Calculate bounds
        all_coords = []
        for traj in all_trajectories:
            all_coords.extend(traj.get_waypoints_2d())

        if all_coords:
            xs, ys = zip(*all_coords)
            margin = max(max(xs) - min(xs), max(ys) - min(ys)) * 0.1
            ax.set_xlim(min(xs) - margin, max(xs) + margin)
            ax.set_ylim(min(ys) - margin, max(ys) + margin)

        ax.set_aspect('equal')
        ax.grid(True, linestyle='--', alpha=0.5)
        ax.set_xlabel('X Position (meters)', fontsize=12)
        ax.set_ylabel('Y Position (meters)', fontsize=12)

        # Plot static full trajectories (faded)
        for i, other in enumerate(others):
            coords = other.get_waypoints_2d()
            if coords:
                xs, ys = zip(*coords)
                ax.plot(xs, ys, color=COLORS['other'][i % len(COLORS['other'])],
                       linestyle='--', alpha=0.2, linewidth=1)

        coords = primary.get_waypoints_2d()
        if coords:
            xs, ys = zip(*coords)
            ax.plot(xs, ys, color=COLORS['primary'],
                   linestyle='-', alpha=0.2, linewidth=1)

        # Initialize moving elements
        drone_markers = []
        trail_lines = []

        # Primary drone marker
        primary_marker, = ax.plot([], [], 'o', color=COLORS['primary'],
                                  markersize=15, label=f"Primary: {primary.drone_id}")
        drone_markers.append(primary_marker)
        primary_trail, = ax.plot([], [], '-', color=COLORS['primary'],
                                linewidth=2, alpha=0.7)
        trail_lines.append(primary_trail)

        # Other drone markers
        for i, other in enumerate(others):
            color = COLORS['other'][i % len(COLORS['other'])]
            marker, = ax.plot([], [], 'o', color=color, markersize=12,
                             label=f"Drone: {other.drone_id}")
            drone_markers.append(marker)
            trail, = ax.plot([], [], '-', color=color, linewidth=1.5, alpha=0.6)
            trail_lines.append(trail)

        # Conflict markers (shown when in conflict)
        conflict_markers = []
        for _ in conflicts:
            marker, = ax.plot([], [], 'X', color=COLORS['conflict'],
                             markersize=20, markeredgewidth=3)
            conflict_markers.append(marker)

        # Time display
        time_text = ax.text(0.02, 0.98, '', transform=ax.transAxes,
                           fontsize=12, verticalalignment='top',
                           fontweight='bold')

        # Status display
        status_text = ax.text(0.98, 0.98, '', transform=ax.transAxes,
                             fontsize=12, verticalalignment='top',
                             horizontalalignment='right')

        ax.legend(loc='lower right', fontsize=9)
        ax.set_title(title, fontsize=14, fontweight='bold')

        # Trail data storage
        trail_data = {i: {'x': [], 'y': []} for i in range(len(all_trajectories))}

        def init():
            for marker in drone_markers:
                marker.set_data([], [])
            for trail in trail_lines:
                trail.set_data([], [])
            for marker in conflict_markers:
                marker.set_data([], [])
            time_text.set_text('')
            status_text.set_text('')
            return drone_markers + trail_lines + conflict_markers + [time_text, status_text]

        def animate(frame):
            t = times[frame]
            time_text.set_text(f'Time: {t:.1f}s')

            # Check if currently in conflict
            in_conflict = any(
                c.conflict_time_start <= t <= c.conflict_time_end
                for c in conflicts
            )

            if in_conflict:
                status_text.set_text('CONFLICT!')
                status_text.set_color(COLORS['conflict'])
            else:
                status_text.set_text('CLEAR')
                status_text.set_color(COLORS['other'][0])

            # Update drone positions
            for i, traj in enumerate(all_trajectories):
                pos = traj.get_position_at_time(t)
                if pos is not None:
                    x, y, z = pos
                    drone_markers[i].set_data([x], [y])

                    if show_trails:
                        trail_data[i]['x'].append(x)
                        trail_data[i]['y'].append(y)
                        # Limit trail length
                        max_trail = 50
                        if len(trail_data[i]['x']) > max_trail:
                            trail_data[i]['x'] = trail_data[i]['x'][-max_trail:]
                            trail_data[i]['y'] = trail_data[i]['y'][-max_trail:]
                        trail_lines[i].set_data(trail_data[i]['x'], trail_data[i]['y'])
                else:
                    drone_markers[i].set_data([], [])

            # Update conflict markers
            for j, conflict in enumerate(conflicts):
                if conflict.conflict_time_start <= t <= conflict.conflict_time_end:
                    x, y, z = conflict.conflict_location
                    conflict_markers[j].set_data([x], [y])
                else:
                    conflict_markers[j].set_data([], [])

            return drone_markers + trail_lines + conflict_markers + [time_text, status_text]

        anim = animation.FuncAnimation(
            fig, animate, init_func=init,
            frames=num_frames, interval=1000/fps, blit=True
        )

        if output_path:
            print(f"Saving animation to: {output_path}")
            writer = animation.PillowWriter(fps=fps)
            anim.save(output_path, writer=writer)
            print(f"Animation saved successfully")

        return anim


    def plot_space_time_diagram(
        self,
        primary: Trajectory,
        others: List[Trajectory],
        conflicts: List[ConflictInfo],
        title: str = "Space-Time Diagram",
        output_path: Optional[str] = None,
        dimension: str = 'x'  # 'x', 'y', or 'xy' (distance from origin)
    ) -> plt.Figure:
        """
        Create a space-time diagram showing trajectory positions over time.

        This 4D visualization projects the 3D spatial trajectory onto a 2D
        plot with time as the horizontal axis and position as vertical.

        Args:
            primary: Primary drone trajectory
            others: List of other drone trajectories
            conflicts: List of detected conflicts
            title: Plot title
            output_path: Optional path to save the figure
            dimension: Which spatial dimension to plot ('x', 'y', or 'xy')

        Returns:
            Matplotlib Figure object
        """
        fig, ax = plt.subplots(figsize=self.figsize, dpi=self.dpi)
        ax.set_facecolor(COLORS['background'])

        all_trajectories = [primary] + others
        t_start = min(t.start_time for t in all_trajectories)
        t_end = max(t.end_time for t in all_trajectories)

        # Sample trajectories
        num_samples = 200
        times = np.linspace(t_start, t_end, num_samples)

        def get_position_value(traj: Trajectory, t: float) -> Optional[float]:
            pos = traj.get_position_at_time(t)
            if pos is None:
                return None
            if dimension == 'x':
                return pos[0]
            elif dimension == 'y':
                return pos[1]
            else:  # 'xy' - distance from origin
                return math.sqrt(pos[0]**2 + pos[1]**2)

        # Plot other trajectories
        for i, other in enumerate(others):
            color = COLORS['other'][i % len(COLORS['other'])]
            t_vals = []
            p_vals = []
            for t in times:
                p = get_position_value(other, t)
                if p is not None:
                    t_vals.append(t)
                    p_vals.append(p)
            if t_vals:
                ax.plot(t_vals, p_vals, color=color, linestyle='--',
                       linewidth=1.5, alpha=0.7, label=f"Drone: {other.drone_id}")

        # Plot primary trajectory
        t_vals = []
        p_vals = []
        for t in times:
            p = get_position_value(primary, t)
            if p is not None:
                t_vals.append(t)
                p_vals.append(p)
        if t_vals:
            ax.plot(t_vals, p_vals, color=COLORS['primary'], linestyle='-',
                   linewidth=2.5, label=f"Primary: {primary.drone_id}")

        # Mark conflict zones
        for conflict in conflicts:
            ax.axvspan(
                conflict.conflict_time_start,
                conflict.conflict_time_end,
                alpha=0.3, color=COLORS['conflict'],
                label='Conflict Window' if conflict == conflicts[0] else ''
            )

        ax.set_xlabel('Time (seconds)', fontsize=12)
        dim_label = {'x': 'X Position', 'y': 'Y Position', 'xy': 'Distance from Origin'}
        ax.set_ylabel(f'{dim_label.get(dimension, "Position")} (meters)', fontsize=12)
        ax.set_title(title, fontsize=14, fontweight='bold')
        ax.legend(loc='upper right', fontsize=10)
        ax.grid(True, linestyle='--', alpha=0.5, color=COLORS['grid'])

        plt.tight_layout()

        if output_path:
            fig.savefig(output_path, dpi=self.dpi, bbox_inches='tight')
            print(f"Saved space-time diagram to: {output_path}")

        return fig

    def plot_conflict_evolution(
        self,
        primary: Trajectory,
        others: List[Trajectory],
        conflicts: List[ConflictInfo],
        title: str = "Conflict Evolution - Distance vs Time",
        output_path: Optional[str] = None
    ) -> plt.Figure:
        """
        Create a plot showing how the distance between drones evolves over time.

        This visualization helps understand the dynamics of conflicts by showing
        how close drones come to each other throughout the mission.

        Args:
            primary: Primary drone trajectory
            others: List of other drone trajectories
            conflicts: List of detected conflicts
            title: Plot title
            output_path: Optional path to save the figure

        Returns:
            Matplotlib Figure object
        """
        fig, ax = plt.subplots(figsize=self.figsize, dpi=self.dpi)
        ax.set_facecolor(COLORS['background'])

        all_trajectories = [primary] + others
        t_start = min(t.start_time for t in all_trajectories)
        t_end = max(t.end_time for t in all_trajectories)

        num_samples = 300
        times = np.linspace(t_start, t_end, num_samples)

        # Plot distance to each other drone
        for i, other in enumerate(others):
            color = COLORS['other'][i % len(COLORS['other'])]
            t_vals = []
            d_vals = []

            for t in times:
                pos1 = primary.get_position_at_time(t)
                pos2 = other.get_position_at_time(t)
                if pos1 is not None and pos2 is not None:
                    distance = math.sqrt(
                        (pos1[0] - pos2[0])**2 +
                        (pos1[1] - pos2[1])**2 +
                        (pos1[2] - pos2[2])**2
                    )
                    t_vals.append(t)
                    d_vals.append(distance)

            if t_vals:
                ax.plot(t_vals, d_vals, color=color, linestyle='-',
                       linewidth=2, label=f"Distance to {other.drone_id}")

        # Plot safety buffer line
        ax.axhline(y=self.safety_buffer, color=COLORS['conflict'],
                   linestyle='--', linewidth=2, label=f'Safety Buffer ({self.safety_buffer}m)')

        # Fill conflict zones
        ax.fill_between(
            [t_start, t_end], 0, self.safety_buffer,
            alpha=0.1, color=COLORS['conflict']
        )

        # Mark specific conflict windows
        for conflict in conflicts:
            ax.axvspan(
                conflict.conflict_time_start,
                conflict.conflict_time_end,
                alpha=0.3, color=COLORS['conflict']
            )
            # Mark minimum separation point
            ax.scatter(
                [(conflict.conflict_time_start + conflict.conflict_time_end) / 2],
                [conflict.min_separation_distance],
                color=COLORS['conflict'], s=100, marker='v', zorder=10,
                label=f'Min sep: {conflict.min_separation_distance:.1f}m' if conflict == conflicts[0] else ''
            )

        ax.set_xlabel('Time (seconds)', fontsize=12)
        ax.set_ylabel('Separation Distance (meters)', fontsize=12)
        ax.set_title(title, fontsize=14, fontweight='bold')
        ax.legend(loc='upper right', fontsize=10)
        ax.grid(True, linestyle='--', alpha=0.5, color=COLORS['grid'])
        ax.set_ylim(bottom=0)

        # Add status annotation
        status = "CONFLICT" if conflicts else "CLEAR"
        status_color = COLORS['conflict'] if conflicts else COLORS['other'][0]
        ax.text(
            0.02, 0.98, f"Status: {status}",
            transform=ax.transAxes,
            fontsize=12, fontweight='bold',
            verticalalignment='top',
            color=status_color,
            bbox=dict(boxstyle='round', facecolor='white', alpha=0.8)
        )

        plt.tight_layout()

        if output_path:
            fig.savefig(output_path, dpi=self.dpi, bbox_inches='tight')
            print(f"Saved conflict evolution plot to: {output_path}")

        return fig

    def plot_4d_summary(
        self,
        primary: Trajectory,
        others: List[Trajectory],
        conflicts: List[ConflictInfo],
        title: str = "4D Summary Dashboard",
        output_path: Optional[str] = None
    ) -> plt.Figure:
        """
        Create a multi-panel 4D summary dashboard.

        Combines 2D trajectory view, 3D view, space-time diagram,
        and conflict evolution into a single comprehensive figure.

        Args:
            primary: Primary drone trajectory
            others: List of other drone trajectories
            conflicts: List of detected conflicts
            title: Overall title
            output_path: Optional path to save the figure

        Returns:
            Matplotlib Figure object
        """
        fig = plt.figure(figsize=(16, 12), dpi=self.dpi)

        # 2D view (top-left)
        ax1 = fig.add_subplot(2, 2, 1)
        ax1.set_facecolor(COLORS['background'])
        for i, other in enumerate(others):
            color = COLORS['other'][i % len(COLORS['other'])]
            self._plot_trajectory_2d(ax1, other, color=color, linestyle='--', alpha=0.7)
        self._plot_trajectory_2d(ax1, primary, color=COLORS['primary'], linewidth=2.5)
        for conflict in conflicts:
            self._plot_conflict_zone_2d(ax1, conflict, show_time_label=True)
        ax1.set_xlabel('X (m)')
        ax1.set_ylabel('Y (m)')
        ax1.set_title('2D Trajectory View', fontsize=12, fontweight='bold')
        ax1.grid(True, linestyle='--', alpha=0.5)
        ax1.set_aspect('equal')

        # 3D view (top-right)
        ax2 = fig.add_subplot(2, 2, 2, projection='3d')
        for i, other in enumerate(others):
            color = COLORS['other'][i % len(COLORS['other'])]
            self._plot_trajectory_3d(ax2, other, color=color, linestyle='--', alpha=0.7)
        self._plot_trajectory_3d(ax2, primary, color=COLORS['primary'], linewidth=2.5)
        for conflict in conflicts:
            self._plot_conflict_sphere_3d(ax2, conflict)
        ax2.set_xlabel('X (m)')
        ax2.set_ylabel('Y (m)')
        ax2.set_zlabel('Z (m)')
        ax2.set_title('3D Spatial View', fontsize=12, fontweight='bold')

        # Space-time diagram (bottom-left)
        ax3 = fig.add_subplot(2, 2, 3)
        ax3.set_facecolor(COLORS['background'])

        all_trajectories = [primary] + others
        t_start = min(t.start_time for t in all_trajectories)
        t_end = max(t.end_time for t in all_trajectories)
        times = np.linspace(t_start, t_end, 100)

        for i, other in enumerate(others):
            color = COLORS['other'][i % len(COLORS['other'])]
            t_vals, x_vals = [], []
            for t in times:
                pos = other.get_position_at_time(t)
                if pos:
                    t_vals.append(t)
                    x_vals.append(pos[0])
            if t_vals:
                ax3.plot(t_vals, x_vals, color=color, linestyle='--', alpha=0.7)

        t_vals, x_vals = [], []
        for t in times:
            pos = primary.get_position_at_time(t)
            if pos:
                t_vals.append(t)
                x_vals.append(pos[0])
        if t_vals:
            ax3.plot(t_vals, x_vals, color=COLORS['primary'], linewidth=2)

        for conflict in conflicts:
            ax3.axvspan(conflict.conflict_time_start, conflict.conflict_time_end,
                       alpha=0.3, color=COLORS['conflict'])

        ax3.set_xlabel('Time (s)')
        ax3.set_ylabel('X Position (m)')
        ax3.set_title('Space-Time Diagram', fontsize=12, fontweight='bold')
        ax3.grid(True, linestyle='--', alpha=0.5)

        # Conflict evolution (bottom-right)
        ax4 = fig.add_subplot(2, 2, 4)
        ax4.set_facecolor(COLORS['background'])

        for i, other in enumerate(others):
            color = COLORS['other'][i % len(COLORS['other'])]
            t_vals, d_vals = [], []
            for t in times:
                pos1 = primary.get_position_at_time(t)
                pos2 = other.get_position_at_time(t)
                if pos1 and pos2:
                    d = math.sqrt(sum((pos1[j] - pos2[j])**2 for j in range(3)))
                    t_vals.append(t)
                    d_vals.append(d)
            if t_vals:
                ax4.plot(t_vals, d_vals, color=color, linewidth=2)

        ax4.axhline(y=self.safety_buffer, color=COLORS['conflict'],
                   linestyle='--', linewidth=2)
        ax4.fill_between([t_start, t_end], 0, self.safety_buffer,
                        alpha=0.1, color=COLORS['conflict'])

        ax4.set_xlabel('Time (s)')
        ax4.set_ylabel('Separation (m)')
        ax4.set_title('Distance Evolution', fontsize=12, fontweight='bold')
        ax4.grid(True, linestyle='--', alpha=0.5)
        ax4.set_ylim(bottom=0)

        # Overall title
        fig.suptitle(title, fontsize=16, fontweight='bold', y=1.02)

        # Status indicator
        status = "CONFLICT DETECTED" if conflicts else "ALL CLEAR"
        status_color = COLORS['conflict'] if conflicts else COLORS['other'][0]
        fig.text(0.5, 0.01, f"Mission Status: {status}",
                ha='center', fontsize=14, fontweight='bold', color=status_color)

        plt.tight_layout()

        if output_path:
            fig.savefig(output_path, dpi=self.dpi, bbox_inches='tight')
            print(f"Saved 4D summary dashboard to: {output_path}")

        return fig


def visualize_scenario(
    scenario_name: str,
    primary: Trajectory,
    others: List[Trajectory],
    result: DeconflictionResult,
    output_dir: str = "output",
    create_2d: bool = True,
    create_3d: bool = True,
    create_animation: bool = True,
    create_4d_extras: bool = False,
    safety_buffer: float = 10.0
) -> Dict[str, str]:
    """
    Convenience function to create all visualizations for a scenario.

    Args:
        scenario_name: Name for output files
        primary: Primary trajectory
        others: Other trajectories
        result: Deconfliction result with conflicts
        output_dir: Directory for output files
        create_2d: Create 2D plot
        create_3d: Create 3D plot
        create_animation: Create animated GIF
        create_4d_extras: Create 4D extras (space-time, conflict evolution, dashboard)
        safety_buffer: Safety buffer for visualization

    Returns:
        Dictionary of output file paths
    """
    output_path = Path(output_dir)
    output_path.mkdir(parents=True, exist_ok=True)

    visualizer = TrajectoryVisualizer(safety_buffer=safety_buffer)
    outputs = {}

    safe_name = scenario_name.lower().replace(" ", "_")

    if create_2d:
        path_2d = str(output_path / f"{safe_name}_2d.png")
        visualizer.plot_2d(
            primary, others, result.conflicts,
            title=f"{scenario_name} - 2D View",
            output_path=path_2d
        )
        outputs['2d'] = path_2d
        plt.close()

    if create_3d:
        path_3d = str(output_path / f"{safe_name}_3d.png")
        visualizer.plot_3d(
            primary, others, result.conflicts,
            title=f"{scenario_name} - 3D View",
            output_path=path_3d
        )
        outputs['3d'] = path_3d
        plt.close()

    if create_animation:
        path_anim = str(output_path / f"{safe_name}_animation.gif")
        visualizer.create_animation(
            primary, others, result.conflicts,
            title=f"{scenario_name} - Animation",
            output_path=path_anim,
            fps=15
        )
        outputs['animation'] = path_anim
        plt.close()

    if create_4d_extras:
        # Space-time diagram
        path_spacetime = str(output_path / f"{safe_name}_spacetime.png")
        visualizer.plot_space_time_diagram(
            primary, others, result.conflicts,
            title=f"{scenario_name} - Space-Time Diagram",
            output_path=path_spacetime
        )
        outputs['spacetime'] = path_spacetime
        plt.close()

        # Conflict evolution plot
        path_evolution = str(output_path / f"{safe_name}_evolution.png")
        visualizer.plot_conflict_evolution(
            primary, others, result.conflicts,
            title=f"{scenario_name} - Conflict Evolution",
            output_path=path_evolution
        )
        outputs['evolution'] = path_evolution
        plt.close()

        # 4D summary dashboard
        path_dashboard = str(output_path / f"{safe_name}_4d_dashboard.png")
        visualizer.plot_4d_summary(
            primary, others, result.conflicts,
            title=f"{scenario_name} - 4D Summary",
            output_path=path_dashboard
        )
        outputs['dashboard'] = path_dashboard
        plt.close()

    return outputs


def plot_scenario_comparison(
    scenarios: List[Dict[str, Any]],
    output_path: str,
    title: str = "Scenario Comparison",
    max_cols: int = 2
) -> str:
    """
    Create a multi-panel comparison of different scenarios.

    Args:
        scenarios: List of scenario dictionaries with keys:
            - 'name': Scenario name
            - 'primary': Primary trajectory
            - 'others': List of other trajectories
            - 'result': DeconflictionResult
        output_path: Path to save the figure
        title: Overall title for the comparison
        max_cols: Maximum columns in the grid

    Returns:
        Path to saved figure

    Example:
        scenarios = [
            {'name': 'Clear', 'primary': p1, 'others': o1, 'result': r1},
            {'name': 'Conflict', 'primary': p2, 'others': o2, 'result': r2},
        ]
        plot_scenario_comparison(scenarios, 'output/comparison.png')
    """
    n_scenarios = len(scenarios)
    if n_scenarios == 0:
        return output_path

    cols = min(max_cols, n_scenarios)
    rows = (n_scenarios + cols - 1) // cols

    fig = plt.figure(figsize=(6 * cols, 5 * rows))
    fig.suptitle(title, fontsize=16, fontweight='bold', y=1.02)

    # Color palette
    colors = ['#2ecc71', '#3498db', '#9b59b6', '#e67e22', '#1abc9c', '#f39c12']
    conflict_color = '#e74c3c'

    for idx, scenario in enumerate(scenarios):
        ax = fig.add_subplot(rows, cols, idx + 1, projection='3d')

        primary = scenario.get('primary')
        others = scenario.get('others', [])
        result = scenario.get('result')
        name = scenario.get('name', f'Scenario {idx + 1}')

        # Plot primary trajectory
        if primary and hasattr(primary, 'waypoints'):
            x = [wp.x for wp in primary.waypoints]
            y = [wp.y for wp in primary.waypoints]
            z = [wp.z for wp in primary.waypoints]
            ax.plot(x, y, z, color=colors[0], linewidth=3,
                    label=f"Primary: {primary.drone_id}")
            ax.scatter(x, y, z, color=colors[0], s=50, edgecolors='black')

        # Plot other trajectories
        for i, other in enumerate(others):
            if hasattr(other, 'waypoints'):
                color = colors[(i + 1) % len(colors)]
                x = [wp.x for wp in other.waypoints]
                y = [wp.y for wp in other.waypoints]
                z = [wp.z for wp in other.waypoints]
                ax.plot(x, y, z, color=color, linewidth=2, linestyle='--',
                        label=f"Other: {other.drone_id}")

        # Plot conflicts
        if result and hasattr(result, 'conflicts') and result.conflicts:
            cx = [c.conflict_location[0] for c in result.conflicts]
            cy = [c.conflict_location[1] for c in result.conflicts]
            cz = [c.conflict_location[2] for c in result.conflicts]
            ax.scatter(cx, cy, cz, color=conflict_color, s=200, marker='X',
                       edgecolors='darkred', linewidth=2, label='Conflict', zorder=5)

        # Status indicator
        is_clear = result.is_clear if result else True
        status = "CLEAR" if is_clear else "CONFLICT"
        status_color = '#27ae60' if is_clear else '#e74c3c'

        ax.set_title(f"{name}\n[{status}]", fontsize=11, fontweight='bold',
                     color=status_color)
        ax.set_xlabel('X (m)', fontsize=9)
        ax.set_ylabel('Y (m)', fontsize=9)
        ax.set_zlabel('Z (m)', fontsize=9)
        ax.legend(fontsize=7, loc='upper left')

    plt.tight_layout()

    Path(output_path).parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(output_path, dpi=150, bbox_inches='tight')
    plt.close(fig)

    return output_path


def create_scenario_summary_grid(
    results: List[Dict[str, Any]],
    output_path: str,
    title: str = "Deconfliction Results Summary"
) -> str:
    """
    Create a summary grid showing pass/fail status for all scenarios.

    Args:
        results: List of result dictionaries with 'scenario_name', 'passed', 'result'
        output_path: Path to save the figure
        title: Title for the summary

    Returns:
        Path to saved figure
    """
    n = len(results)
    if n == 0:
        return output_path

    # Calculate grid dimensions
    cols = min(5, n)
    rows = (n + cols - 1) // cols

    fig, axes = plt.subplots(rows, cols, figsize=(3 * cols, 2 * rows))
    fig.suptitle(title, fontsize=14, fontweight='bold')

    # Flatten axes for easy iteration
    if rows == 1 and cols == 1:
        axes = [[axes]]
    elif rows == 1:
        axes = [axes]
    elif cols == 1:
        axes = [[ax] for ax in axes]

    flat_axes = [ax for row in axes for ax in row]

    for idx, ax in enumerate(flat_axes):
        if idx < n:
            result = results[idx]
            name = result.get('scenario_name', f'Scenario {idx + 1}')
            passed = result.get('passed', False)
            is_clear = result.get('result', {}).get('is_clear', True)

            # Background color based on status
            if passed:
                bg_color = '#d4edda' if is_clear else '#fff3cd'
            else:
                bg_color = '#f8d7da'

            ax.set_facecolor(bg_color)

            # Status text
            status = "CLEAR" if is_clear else "CONFLICT"
            test_status = "PASS" if passed else "FAIL"

            ax.text(0.5, 0.6, status, ha='center', va='center',
                    fontsize=14, fontweight='bold',
                    color='#155724' if is_clear else '#856404')
            ax.text(0.5, 0.3, test_status, ha='center', va='center',
                    fontsize=10, color='#155724' if passed else '#721c24')

            # Short name
            short_name = name[:15] + '...' if len(name) > 15 else name
            ax.set_title(short_name, fontsize=9)
        else:
            ax.axis('off')

        ax.set_xticks([])
        ax.set_yticks([])
        ax.set_xlim(0, 1)
        ax.set_ylim(0, 1)

    plt.tight_layout()

    Path(output_path).parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(output_path, dpi=150, bbox_inches='tight')
    plt.close(fig)

    return output_path
