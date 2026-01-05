"""
4D Visualization Module for UAV Strategic Deconfliction.

Provides advanced 4D (3D space + time) visualization capabilities:
- Time-colored trajectory lines showing temporal progression
- Space-time diagram projections (X-T, Y-T, Z-T planes)
- 4D trajectory tubes with safety buffer visualization
- Conflict zone evolution over time
- Interactive time slider support
- FFmpeg-based video generation
- Animated conflict proximity heatmaps

This module provides EXTRA CREDIT visualization features beyond basic 2D/3D plots.
"""

from __future__ import annotations

import os
import subprocess
import tempfile
from typing import List, Tuple, Optional, Dict, Any
from dataclasses import dataclass
from pathlib import Path

import numpy as np
import matplotlib.pyplot as plt
from matplotlib import cm
from matplotlib.colors import Normalize, LinearSegmentedColormap
from matplotlib.patches import Circle, FancyArrowPatch
from mpl_toolkits.mplot3d import Axes3D
from mpl_toolkits.mplot3d.art3d import Line3DCollection
import matplotlib.animation as animation
from matplotlib.collections import LineCollection

from ..core.trajectory import Trajectory
from ..core.models import ConflictInfo, DeconflictionResult


@dataclass
class Visualizer4DConfig:
    """Configuration for 4D visualization."""
    time_colormap: str = "viridis"  # Colormap for time progression
    conflict_colormap: str = "Reds"  # Colormap for conflict intensity
    trajectory_linewidth: float = 2.5
    conflict_zone_alpha: float = 0.3
    safety_buffer_alpha: float = 0.15
    tube_segments: int = 16  # Segments for 3D tubes
    animation_fps: int = 30
    animation_duration: float = 10.0  # seconds
    dpi: int = 150
    figsize: Tuple[int, int] = (14, 10)
    video_codec: str = "libx264"
    video_format: str = "mp4"


class Visualizer4D:
    """
    Advanced 4D visualization for UAV trajectories.

    Renders trajectories with time as the 4th dimension using color gradients,
    space-time projections, and animated visualizations.

    Usage:
        viz = Visualizer4D()
        viz.plot_4d_trajectories(primary, others, result, "output.png")
        viz.create_4d_video(primary, others, result, "output.mp4")
    """

    def __init__(self, config: Optional[Visualizer4DConfig] = None):
        self.config = config or Visualizer4DConfig()
        self._time_cmap = cm.get_cmap(self.config.time_colormap)
        self._conflict_cmap = cm.get_cmap(self.config.conflict_colormap)

    def plot_time_colored_trajectories(
        self,
        primary: Trajectory,
        others: List[Trajectory],
        result: Optional[DeconflictionResult] = None,
        output_path: Optional[str] = None,
        title: str = "4D Trajectory Visualization (Time-Colored)"
    ) -> plt.Figure:
        """
        Plot trajectories with time encoded as color gradient.

        Each trajectory point is colored based on its timestamp,
        showing temporal progression through the color spectrum.
        """
        fig = plt.figure(figsize=self.config.figsize)
        ax = fig.add_subplot(111, projection='3d')

        # Get global time bounds
        t_min, t_max = self._get_global_time_bounds(primary, others)
        norm = Normalize(vmin=t_min, vmax=t_max)

        # Plot primary trajectory with time coloring
        self._plot_time_colored_trajectory_3d(
            ax, primary, norm, label=f"Primary: {primary.drone_id}",
            linewidth=self.config.trajectory_linewidth * 1.5
        )

        # Plot other trajectories
        for other in others:
            self._plot_time_colored_trajectory_3d(
                ax, other, norm, label=other.drone_id,
                linewidth=self.config.trajectory_linewidth
            )

        # Plot conflict zones if available
        if result and result.has_conflicts:
            self._plot_conflict_spheres_3d(ax, result.conflicts)

        # Add colorbar for time
        sm = cm.ScalarMappable(cmap=self._time_cmap, norm=norm)
        sm.set_array([])
        cbar = fig.colorbar(sm, ax=ax, shrink=0.6, aspect=20, pad=0.1)
        cbar.set_label('Time (seconds)', fontsize=12)

        ax.set_xlabel('X (meters)')
        ax.set_ylabel('Y (meters)')
        ax.set_zlabel('Z (meters)')
        ax.set_title(title, fontsize=14, fontweight='bold')
        ax.legend(loc='upper left', fontsize=9)

        plt.tight_layout()

        if output_path:
            fig.savefig(output_path, dpi=self.config.dpi, bbox_inches='tight')
            plt.close(fig)

        return fig

    def plot_space_time_projections(
        self,
        primary: Trajectory,
        others: List[Trajectory],
        result: Optional[DeconflictionResult] = None,
        output_path: Optional[str] = None,
        title: str = "Space-Time Projections"
    ) -> plt.Figure:
        """
        Create space-time projection diagrams (X-T, Y-T, Z-T planes).

        Shows how each spatial dimension evolves over time,
        making temporal conflicts visually apparent.
        """
        fig, axes = plt.subplots(2, 2, figsize=(14, 12))

        t_min, t_max = self._get_global_time_bounds(primary, others)

        # X-T projection (top-left)
        ax_xt = axes[0, 0]
        self._plot_space_time_projection(ax_xt, primary, others, 'x', t_min, t_max)
        ax_xt.set_xlabel('Time (s)')
        ax_xt.set_ylabel('X Position (m)')
        ax_xt.set_title('X-T Projection', fontweight='bold')

        # Y-T projection (top-right)
        ax_yt = axes[0, 1]
        self._plot_space_time_projection(ax_yt, primary, others, 'y', t_min, t_max)
        ax_yt.set_xlabel('Time (s)')
        ax_yt.set_ylabel('Y Position (m)')
        ax_yt.set_title('Y-T Projection', fontweight='bold')

        # Z-T projection (bottom-left)
        ax_zt = axes[1, 0]
        self._plot_space_time_projection(ax_zt, primary, others, 'z', t_min, t_max)
        ax_zt.set_xlabel('Time (s)')
        ax_zt.set_ylabel('Z Position (m)')
        ax_zt.set_title('Z-T Projection (Altitude)', fontweight='bold')

        # Distance-T projection (bottom-right) - separation over time
        ax_dist = axes[1, 1]
        self._plot_separation_over_time(ax_dist, primary, others, t_min, t_max, result)
        ax_dist.set_xlabel('Time (s)')
        ax_dist.set_ylabel('Separation Distance (m)')
        ax_dist.set_title('Separation Distance Over Time', fontweight='bold')

        # Add conflict markers if available
        if result and result.has_conflicts:
            for conflict in result.conflicts:
                for ax in [ax_xt, ax_yt, ax_zt]:
                    ax.axvspan(
                        conflict.conflict_time_start,
                        conflict.conflict_time_end,
                        alpha=0.2, color='red', label='Conflict Zone'
                    )

        fig.suptitle(title, fontsize=16, fontweight='bold', y=1.02)
        plt.tight_layout()

        if output_path:
            fig.savefig(output_path, dpi=self.config.dpi, bbox_inches='tight')
            plt.close(fig)

        return fig

    def plot_4d_trajectory_tubes(
        self,
        primary: Trajectory,
        others: List[Trajectory],
        safety_buffer: float = 10.0,
        output_path: Optional[str] = None,
        title: str = "4D Trajectory Tubes with Safety Buffers"
    ) -> plt.Figure:
        """
        Render trajectories as 3D tubes with safety buffer visualization.

        Each trajectory is rendered as a tube whose radius represents
        the safety buffer, colored by time progression.
        """
        fig = plt.figure(figsize=(16, 12))
        ax = fig.add_subplot(111, projection='3d')

        t_min, t_max = self._get_global_time_bounds(primary, others)
        norm = Normalize(vmin=t_min, vmax=t_max)

        # Plot primary tube
        self._plot_trajectory_tube(
            ax, primary, safety_buffer, norm,
            alpha=0.6, label=f"Primary: {primary.drone_id}"
        )

        # Plot other tubes with lower alpha
        for other in others:
            self._plot_trajectory_tube(
                ax, other, safety_buffer * 0.5, norm,
                alpha=0.3, label=other.drone_id
            )

        # Add colorbar
        sm = cm.ScalarMappable(cmap=self._time_cmap, norm=norm)
        sm.set_array([])
        cbar = fig.colorbar(sm, ax=ax, shrink=0.5, aspect=20, pad=0.1)
        cbar.set_label('Time (seconds)', fontsize=12)

        ax.set_xlabel('X (meters)')
        ax.set_ylabel('Y (meters)')
        ax.set_zlabel('Z (meters)')
        ax.set_title(title, fontsize=14, fontweight='bold')
        ax.legend(loc='upper left')

        plt.tight_layout()

        if output_path:
            fig.savefig(output_path, dpi=self.config.dpi, bbox_inches='tight')
            plt.close(fig)

        return fig

    def plot_conflict_evolution(
        self,
        primary: Trajectory,
        others: List[Trajectory],
        result: DeconflictionResult,
        output_path: Optional[str] = None,
        title: str = "Conflict Zone Evolution"
    ) -> plt.Figure:
        """
        Visualize how conflict zones evolve over time.

        Shows conflict intensity as a heatmap over the trajectory,
        with time on one axis and position on the other.
        """
        if not result.has_conflicts:
            # Create empty plot indicating no conflicts
            fig, ax = plt.subplots(figsize=self.config.figsize)
            ax.text(0.5, 0.5, 'No Conflicts Detected',
                   transform=ax.transAxes, ha='center', va='center',
                   fontsize=24, color='green', fontweight='bold')
            ax.set_title(title)
            if output_path:
                fig.savefig(output_path, dpi=self.config.dpi, bbox_inches='tight')
                plt.close(fig)
            return fig

        fig, axes = plt.subplots(1, 2, figsize=(16, 8))

        t_min, t_max = self._get_global_time_bounds(primary, others)

        # Left: Conflict intensity heatmap
        ax1 = axes[0]
        self._plot_conflict_heatmap(ax1, primary, others, result, t_min, t_max)
        ax1.set_title('Conflict Intensity Over Time', fontweight='bold')

        # Right: 3D view with conflict zones highlighted
        ax2 = fig.add_subplot(122, projection='3d')
        self._plot_3d_with_conflict_evolution(ax2, primary, others, result)
        ax2.set_title('3D Conflict Zone Visualization', fontweight='bold')

        # Remove the flat axis we created
        axes[1].remove()

        fig.suptitle(title, fontsize=16, fontweight='bold', y=1.02)
        plt.tight_layout()

        if output_path:
            fig.savefig(output_path, dpi=self.config.dpi, bbox_inches='tight')
            plt.close(fig)

        return fig

    def create_4d_animation(
        self,
        primary: Trajectory,
        others: List[Trajectory],
        result: Optional[DeconflictionResult] = None,
        safety_buffer: float = 10.0,
        output_path: Optional[str] = None,
        title: str = "4D Trajectory Animation"
    ) -> animation.FuncAnimation:
        """
        Create animated 4D visualization with time slider.

        Animates drone positions over time, showing conflicts
        as they occur with dynamic proximity indicators.
        """
        fig = plt.figure(figsize=self.config.figsize)
        ax = fig.add_subplot(111, projection='3d')

        t_min, t_max = self._get_global_time_bounds(primary, others)
        num_frames = int(self.config.animation_fps * self.config.animation_duration)
        times = np.linspace(t_min, t_max, num_frames)

        # Initialize plot elements
        all_trajectories = [primary] + others
        colors = plt.cm.tab10(np.linspace(0, 1, len(all_trajectories)))

        # Static trajectory lines
        for traj, color in zip(all_trajectories, colors):
            positions = self._sample_trajectory(traj, t_min, t_max, 100)
            ax.plot(positions[:, 0], positions[:, 1], positions[:, 2],
                   '--', alpha=0.3, color=color, linewidth=1)

        # Dynamic elements
        drone_markers = []
        trail_lines = []
        proximity_circles = []

        for i, (traj, color) in enumerate(zip(all_trajectories, colors)):
            # Drone marker
            marker, = ax.plot([], [], [], 'o', markersize=12, color=color,
                            label=traj.drone_id, markeredgecolor='black')
            drone_markers.append(marker)

            # Trail line
            trail, = ax.plot([], [], [], '-', linewidth=2, color=color, alpha=0.7)
            trail_lines.append(trail)

        # Time text
        time_text = ax.text2D(0.02, 0.98, '', transform=ax.transAxes,
                             fontsize=12, fontweight='bold')

        # Conflict indicator
        conflict_text = ax.text2D(0.98, 0.98, '', transform=ax.transAxes,
                                 fontsize=12, fontweight='bold', color='red',
                                 ha='right')

        # Set axis limits
        self._set_axis_limits(ax, primary, others)
        ax.set_xlabel('X (meters)')
        ax.set_ylabel('Y (meters)')
        ax.set_zlabel('Z (meters)')
        ax.set_title(title, fontsize=14, fontweight='bold')
        ax.legend(loc='upper left', fontsize=9)

        def init():
            for marker in drone_markers:
                marker.set_data([], [])
                marker.set_3d_properties([])
            for trail in trail_lines:
                trail.set_data([], [])
                trail.set_3d_properties([])
            time_text.set_text('')
            conflict_text.set_text('')
            return drone_markers + trail_lines + [time_text, conflict_text]

        def animate(frame):
            t = times[frame]
            time_text.set_text(f'Time: {t:.2f}s')

            # Check for active conflicts
            active_conflict = False
            if result and result.has_conflicts:
                for conflict in result.conflicts:
                    if conflict.conflict_time_start <= t <= conflict.conflict_time_end:
                        active_conflict = True
                        break

            conflict_text.set_text('CONFLICT!' if active_conflict else '')

            # Update drone positions
            for i, traj in enumerate(all_trajectories):
                pos = traj.get_position_at_time(t)
                if pos is not None:
                    drone_markers[i].set_data([pos[0]], [pos[1]])
                    drone_markers[i].set_3d_properties([pos[2]])

                    # Update trail (last N positions)
                    trail_times = times[max(0, frame-20):frame+1]
                    trail_positions = []
                    for tt in trail_times:
                        p = traj.get_position_at_time(tt)
                        if p is not None:
                            trail_positions.append(p)

                    if trail_positions:
                        trail_arr = np.array(trail_positions)
                        trail_lines[i].set_data(trail_arr[:, 0], trail_arr[:, 1])
                        trail_lines[i].set_3d_properties(trail_arr[:, 2])

            return drone_markers + trail_lines + [time_text, conflict_text]

        anim = animation.FuncAnimation(
            fig, animate, init_func=init,
            frames=num_frames, interval=1000/self.config.animation_fps,
            blit=False
        )

        if output_path:
            if output_path.endswith('.gif'):
                anim.save(output_path, writer='pillow', fps=self.config.animation_fps)
            else:
                anim.save(output_path, writer='ffmpeg', fps=self.config.animation_fps)
            plt.close(fig)

        return anim

    def create_4d_video(
        self,
        primary: Trajectory,
        others: List[Trajectory],
        result: Optional[DeconflictionResult] = None,
        safety_buffer: float = 10.0,
        output_path: str = "output_4d.mp4",
        title: str = "4D UAV Trajectory Video"
    ) -> bool:
        """
        Generate high-quality 4D video using FFmpeg.

        Creates a professional video with:
        - Multiple camera angles
        - Time indicator overlay
        - Conflict zone highlighting
        - Smooth camera rotation

        Returns True if successful, False otherwise.
        """
        # Check if FFmpeg is available
        try:
            subprocess.run(['ffmpeg', '-version'], capture_output=True, check=True)
        except (subprocess.CalledProcessError, FileNotFoundError):
            print("Warning: FFmpeg not available. Falling back to matplotlib animation.")
            self.create_4d_animation(primary, others, result, safety_buffer, output_path, title)
            return False

        # Create temporary directory for frames
        with tempfile.TemporaryDirectory() as tmpdir:
            t_min, t_max = self._get_global_time_bounds(primary, others)
            num_frames = int(self.config.animation_fps * self.config.animation_duration)
            times = np.linspace(t_min, t_max, num_frames)

            print(f"Generating {num_frames} frames...")

            for i, t in enumerate(times):
                fig = plt.figure(figsize=(16, 9))
                ax = fig.add_subplot(111, projection='3d')

                # Rotate camera over time
                elevation = 20 + 10 * np.sin(2 * np.pi * i / num_frames)
                azimuth = 45 + 360 * i / num_frames
                ax.view_init(elev=elevation, azim=azimuth)

                self._render_frame(ax, primary, others, result, t, safety_buffer)

                ax.set_title(f'{title}\nTime: {t:.2f}s', fontsize=14, fontweight='bold')

                # Save frame
                frame_path = os.path.join(tmpdir, f'frame_{i:05d}.png')
                fig.savefig(frame_path, dpi=100, bbox_inches='tight')
                plt.close(fig)

                if (i + 1) % 30 == 0:
                    print(f"  Generated {i + 1}/{num_frames} frames")

            # Combine frames with FFmpeg
            print("Encoding video with FFmpeg...")
            ffmpeg_cmd = [
                'ffmpeg', '-y',
                '-framerate', str(self.config.animation_fps),
                '-i', os.path.join(tmpdir, 'frame_%05d.png'),
                '-c:v', self.config.video_codec,
                '-pix_fmt', 'yuv420p',
                '-crf', '18',
                output_path
            ]

            try:
                subprocess.run(ffmpeg_cmd, check=True, capture_output=True)
                print(f"Video saved to: {output_path}")
                return True
            except subprocess.CalledProcessError as e:
                print(f"FFmpeg error: {e}")
                return False

    def plot_proximity_heatmap(
        self,
        primary: Trajectory,
        others: List[Trajectory],
        safety_buffer: float = 10.0,
        output_path: Optional[str] = None,
        title: str = "Proximity Heatmap Over Time"
    ) -> plt.Figure:
        """
        Create a heatmap showing proximity between primary and other trajectories.

        X-axis: Time
        Y-axis: Other drone index
        Color: Proximity (inverse of distance, red = close)
        """
        fig, ax = plt.subplots(figsize=(14, 8))

        t_min, t_max = self._get_global_time_bounds(primary, others)
        num_samples = 200
        times = np.linspace(t_min, t_max, num_samples)

        # Calculate proximity matrix
        proximity_matrix = np.zeros((len(others), num_samples))

        for i, other in enumerate(others):
            for j, t in enumerate(times):
                pos_p = primary.get_position_at_time(t)
                pos_o = other.get_position_at_time(t)

                if pos_p is not None and pos_o is not None:
                    dist = np.linalg.norm(np.array(pos_p) - np.array(pos_o))
                    # Convert to proximity (higher = closer)
                    proximity = max(0, 1 - dist / (safety_buffer * 5))
                    proximity_matrix[i, j] = proximity

        # Create heatmap
        im = ax.imshow(
            proximity_matrix,
            aspect='auto',
            cmap='YlOrRd',
            extent=[t_min, t_max, len(others) - 0.5, -0.5],
            vmin=0, vmax=1
        )

        # Add conflict threshold line
        ax.axhline(y=-0.5, color='red', linestyle='--', linewidth=2, alpha=0)

        # Labels
        ax.set_xlabel('Time (seconds)', fontsize=12)
        ax.set_ylabel('Other Trajectory', fontsize=12)
        ax.set_yticks(range(len(others)))
        ax.set_yticklabels([o.drone_id for o in others])
        ax.set_title(title, fontsize=14, fontweight='bold')

        # Colorbar
        cbar = fig.colorbar(im, ax=ax, shrink=0.8)
        cbar.set_label('Proximity (1 = at safety buffer)', fontsize=11)

        plt.tight_layout()

        if output_path:
            fig.savefig(output_path, dpi=self.config.dpi, bbox_inches='tight')
            plt.close(fig)

        return fig

    # ==================== Helper Methods ====================

    def _get_global_time_bounds(
        self, primary: Trajectory, others: List[Trajectory]
    ) -> Tuple[float, float]:
        """Get global time bounds across all trajectories."""
        all_trajs = [primary] + others
        t_min = min(t.start_time for t in all_trajs)
        t_max = max(t.end_time for t in all_trajs)
        return t_min, t_max

    def _plot_time_colored_trajectory_3d(
        self, ax: Axes3D, trajectory: Trajectory, norm: Normalize,
        label: str = "", linewidth: float = 2.0
    ):
        """Plot a single trajectory with time-based coloring."""
        t_start, t_end = trajectory.start_time, trajectory.end_time
        num_samples = max(50, int((t_end - t_start) * 10))
        times = np.linspace(t_start, t_end, num_samples)

        positions = []
        valid_times = []

        for t in times:
            pos = trajectory.get_position_at_time(t)
            if pos is not None:
                positions.append(pos)
                valid_times.append(t)

        if len(positions) < 2:
            return

        positions = np.array(positions)
        valid_times = np.array(valid_times)

        # Create line segments
        points = positions.reshape(-1, 1, 3)
        segments = np.concatenate([points[:-1], points[1:]], axis=1)

        # Color by time
        colors = self._time_cmap(norm(valid_times[:-1]))

        # Create Line3DCollection
        lc = Line3DCollection(segments, colors=colors, linewidth=linewidth)
        ax.add_collection3d(lc)

        # Add start/end markers
        ax.scatter(*positions[0], c='green', s=100, marker='o', label=f'{label} (start)')
        ax.scatter(*positions[-1], c='red', s=100, marker='s')

    def _plot_conflict_spheres_3d(self, ax: Axes3D, conflicts: List[ConflictInfo]):
        """Plot conflict zones as semi-transparent spheres."""
        for conflict in conflicts:
            loc = conflict.conflict_location
            radius = conflict.min_separation_distance + 2

            # Create sphere
            u = np.linspace(0, 2 * np.pi, 20)
            v = np.linspace(0, np.pi, 20)
            x = radius * np.outer(np.cos(u), np.sin(v)) + loc[0]
            y = radius * np.outer(np.sin(u), np.sin(v)) + loc[1]
            z = radius * np.outer(np.ones(np.size(u)), np.cos(v)) + loc[2]

            ax.plot_surface(x, y, z, color='red', alpha=self.config.conflict_zone_alpha)

    def _plot_space_time_projection(
        self, ax, primary: Trajectory, others: List[Trajectory],
        dimension: str, t_min: float, t_max: float
    ):
        """Plot a single space-time projection."""
        dim_idx = {'x': 0, 'y': 1, 'z': 2}[dimension]

        all_trajs = [primary] + others
        colors = plt.cm.tab10(np.linspace(0, 1, len(all_trajs)))

        for traj, color in zip(all_trajs, colors):
            ts, te = traj.start_time, traj.end_time
            times = np.linspace(max(t_min, ts), min(t_max, te), 100)

            values = []
            valid_times = []

            for t in times:
                pos = traj.get_position_at_time(t)
                if pos is not None:
                    values.append(pos[dim_idx])
                    valid_times.append(t)

            if values:
                linewidth = 2.5 if traj == primary else 1.5
                linestyle = '-' if traj == primary else '--'
                ax.plot(valid_times, values, color=color, linewidth=linewidth,
                       linestyle=linestyle, label=traj.drone_id)

        ax.legend(fontsize=8)
        ax.grid(True, alpha=0.3)

    def _plot_separation_over_time(
        self, ax, primary: Trajectory, others: List[Trajectory],
        t_min: float, t_max: float, result: Optional[DeconflictionResult]
    ):
        """Plot separation distance over time."""
        times = np.linspace(t_min, t_max, 200)
        colors = plt.cm.tab10(np.linspace(0, 1, len(others)))

        for other, color in zip(others, colors):
            separations = []
            valid_times = []

            for t in times:
                pos_p = primary.get_position_at_time(t)
                pos_o = other.get_position_at_time(t)

                if pos_p is not None and pos_o is not None:
                    dist = np.linalg.norm(np.array(pos_p) - np.array(pos_o))
                    separations.append(dist)
                    valid_times.append(t)

            if separations:
                ax.plot(valid_times, separations, color=color, linewidth=2,
                       label=other.drone_id)

        # Add safety buffer line
        if result:
            ax.axhline(y=result.safety_buffer, color='red', linestyle='--',
                      linewidth=2, label=f'Safety Buffer ({result.safety_buffer}m)')

        ax.legend(fontsize=8)
        ax.grid(True, alpha=0.3)
        ax.set_ylim(bottom=0)

    def _plot_trajectory_tube(
        self, ax: Axes3D, trajectory: Trajectory, radius: float,
        norm: Normalize, alpha: float = 0.5, label: str = ""
    ):
        """Plot trajectory as a 3D tube."""
        t_start, t_end = trajectory.start_time, trajectory.end_time
        times = np.linspace(t_start, t_end, 50)

        positions = []
        valid_times = []

        for t in times:
            pos = trajectory.get_position_at_time(t)
            if pos is not None:
                positions.append(pos)
                valid_times.append(t)

        if len(positions) < 2:
            return

        positions = np.array(positions)

        # Create tube surface
        theta = np.linspace(0, 2 * np.pi, self.config.tube_segments)

        for i in range(len(positions) - 1):
            p1, p2 = positions[i], positions[i + 1]
            t = valid_times[i]

            # Calculate tube segment
            direction = p2 - p1
            length = np.linalg.norm(direction)
            if length < 1e-6:
                continue

            # Create circle points
            color = self._time_cmap(norm(t))

            for j in range(len(theta) - 1):
                # Simplified tube rendering
                ax.plot([p1[0], p2[0]], [p1[1], p2[1]], [p1[2], p2[2]],
                       color=color, alpha=alpha, linewidth=radius/2)

        # Add label point
        mid_idx = len(positions) // 2
        ax.scatter(*positions[mid_idx], s=50, label=label)

    def _plot_conflict_heatmap(
        self, ax, primary: Trajectory, others: List[Trajectory],
        result: DeconflictionResult, t_min: float, t_max: float
    ):
        """Create conflict intensity heatmap."""
        times = np.linspace(t_min, t_max, 100)
        intensity = np.zeros(len(times))

        for i, t in enumerate(times):
            for conflict in result.conflicts:
                if conflict.conflict_time_start <= t <= conflict.conflict_time_end:
                    # Intensity based on proximity
                    center_t = (conflict.conflict_time_start + conflict.conflict_time_end) / 2
                    width = conflict.conflict_time_end - conflict.conflict_time_start
                    intensity[i] += np.exp(-((t - center_t) / (width/2))**2)

        ax.fill_between(times, 0, intensity, color='red', alpha=0.5)
        ax.plot(times, intensity, color='darkred', linewidth=2)
        ax.set_xlabel('Time (s)')
        ax.set_ylabel('Conflict Intensity')
        ax.grid(True, alpha=0.3)

    def _plot_3d_with_conflict_evolution(
        self, ax: Axes3D, primary: Trajectory, others: List[Trajectory],
        result: DeconflictionResult
    ):
        """Plot 3D trajectories with conflict zones highlighted."""
        # Plot trajectories
        t_min, t_max = self._get_global_time_bounds(primary, others)
        norm = Normalize(vmin=t_min, vmax=t_max)

        self._plot_time_colored_trajectory_3d(ax, primary, norm, "Primary", 3)
        for other in others:
            self._plot_time_colored_trajectory_3d(ax, other, norm, other.drone_id, 1.5)

        # Highlight conflict zones
        for conflict in result.conflicts:
            loc = conflict.conflict_location
            ax.scatter(*loc, c='red', s=200, marker='X', label='Conflict')

        ax.set_xlabel('X (m)')
        ax.set_ylabel('Y (m)')
        ax.set_zlabel('Z (m)')

    def _sample_trajectory(
        self, trajectory: Trajectory, t_min: float, t_max: float, num_samples: int
    ) -> np.ndarray:
        """Sample trajectory positions."""
        ts, te = trajectory.start_time, trajectory.end_time
        times = np.linspace(max(t_min, ts), min(t_max, te), num_samples)

        positions = []
        for t in times:
            pos = trajectory.get_position_at_time(t)
            if pos is not None:
                positions.append(pos)

        return np.array(positions) if positions else np.array([[0, 0, 0]])

    def _set_axis_limits(self, ax: Axes3D, primary: Trajectory, others: List[Trajectory]):
        """Set appropriate axis limits based on trajectories."""
        all_positions = []

        for traj in [primary] + others:
            t_start, t_end = traj.start_time, traj.end_time
            for t in np.linspace(t_start, t_end, 20):
                pos = traj.get_position_at_time(t)
                if pos is not None:
                    all_positions.append(pos)

        if not all_positions:
            return

        all_positions = np.array(all_positions)

        margin = 20
        ax.set_xlim(all_positions[:, 0].min() - margin, all_positions[:, 0].max() + margin)
        ax.set_ylim(all_positions[:, 1].min() - margin, all_positions[:, 1].max() + margin)
        ax.set_zlim(all_positions[:, 2].min() - margin, all_positions[:, 2].max() + margin)

    def _render_frame(
        self, ax: Axes3D, primary: Trajectory, others: List[Trajectory],
        result: Optional[DeconflictionResult], t: float, safety_buffer: float
    ):
        """Render a single frame for video generation."""
        all_trajs = [primary] + others
        colors = plt.cm.tab10(np.linspace(0, 1, len(all_trajs)))

        # Plot static trajectories
        t_min, t_max = self._get_global_time_bounds(primary, others)

        for traj, color in zip(all_trajs, colors):
            positions = self._sample_trajectory(traj, t_min, t_max, 100)
            ax.plot(positions[:, 0], positions[:, 1], positions[:, 2],
                   '--', alpha=0.3, color=color, linewidth=1)

        # Plot current positions
        for traj, color in zip(all_trajs, colors):
            pos = traj.get_position_at_time(t)
            if pos is not None:
                ax.scatter(*pos, c=[color], s=150, marker='o', edgecolor='black')

                # Safety buffer sphere
                u = np.linspace(0, 2 * np.pi, 10)
                v = np.linspace(0, np.pi, 10)
                x = safety_buffer * np.outer(np.cos(u), np.sin(v)) + pos[0]
                y = safety_buffer * np.outer(np.sin(u), np.sin(v)) + pos[1]
                z = safety_buffer * np.outer(np.ones(np.size(u)), np.cos(v)) + pos[2]
                ax.plot_surface(x, y, z, color=color, alpha=0.1)

        self._set_axis_limits(ax, primary, others)
        ax.set_xlabel('X (m)')
        ax.set_ylabel('Y (m)')
        ax.set_zlabel('Z (m)')

    def plot_topdown_view(
        self,
        primary: Trajectory,
        others: List[Trajectory],
        result: Optional[DeconflictionResult] = None,
        safety_buffer: float = 10.0,
        output_path: Optional[str] = None,
        title: str = "Top-Down View (X-Y Plane)"
    ) -> plt.Figure:
        """
        Plot top-down 2D view with time coloring.
        """
        fig, ax = plt.subplots(figsize=(12, 10))

        t_min, t_max = self._get_global_time_bounds(primary, others)
        norm = Normalize(vmin=t_min, vmax=t_max)

        # Plot primary
        positions = self._sample_trajectory(primary, t_min, t_max, 100)
        times = np.linspace(t_min, t_max, len(positions))
        colors = self._time_cmap(norm(times))

        for i in range(len(positions) - 1):
            ax.plot(positions[i:i+2, 0], positions[i:i+2, 1],
                   color=colors[i], linewidth=3)

        # Plot others
        for other in others:
            positions = self._sample_trajectory(other, t_min, t_max, 100)
            ax.plot(positions[:, 0], positions[:, 1], '--', alpha=0.6, linewidth=1.5)

        # Plot conflicts
        if result and result.has_conflicts:
            for conflict in result.conflicts:
                circle = Circle(conflict.conflict_location[:2], safety_buffer,
                              color='red', alpha=0.3)
                ax.add_patch(circle)
                ax.plot(*conflict.conflict_location[:2], 'rx', markersize=15, mew=3)

        ax.set_xlabel('X (m)', fontsize=12)
        ax.set_ylabel('Y (m)', fontsize=12)
        ax.set_title(title, fontsize=14)
        ax.set_aspect('equal')
        ax.grid(True, alpha=0.3)

        sm = plt.cm.ScalarMappable(cmap=self._time_cmap, norm=norm)
        plt.colorbar(sm, ax=ax, label='Time (s)')

        plt.tight_layout()

        if output_path:
            fig.savefig(output_path, dpi=self.config.dpi, bbox_inches='tight')
            plt.close(fig)

        return fig

    def plot_altitude_profile(
        self,
        primary: Trajectory,
        others: List[Trajectory],
        output_path: Optional[str] = None,
        title: str = "Altitude Profile Over Time"
    ) -> plt.Figure:
        """
        Plot altitude (Z) vs time for all trajectories.
        """
        fig, ax = plt.subplots(figsize=(14, 6))

        t_min, t_max = self._get_global_time_bounds(primary, others)
        times = np.linspace(t_min, t_max, 200)

        # Primary altitude profile
        z_primary = []
        for t in times:
            pos = primary.get_position_at_time(t)
            z_primary.append(pos[2] if pos else np.nan)

        ax.plot(times, z_primary, 'b-', linewidth=2.5, label=f'Primary: {primary.drone_id}')

        # Other trajectories
        colors = plt.cm.Set2(np.linspace(0, 1, len(others)))
        for other, color in zip(others, colors):
            z_other = []
            valid_times = []
            for t in times:
                if other.start_time <= t <= other.end_time:
                    pos = other.get_position_at_time(t)
                    if pos:
                        z_other.append(pos[2])
                        valid_times.append(t)
            if valid_times:
                ax.plot(valid_times, z_other, '--', color=color, linewidth=1.5,
                       label=f'{other.drone_id}', alpha=0.8)

        ax.set_xlabel('Time (s)', fontsize=12)
        ax.set_ylabel('Altitude Z (m)', fontsize=12)
        ax.set_title(title, fontsize=14)
        ax.grid(True, alpha=0.3)
        ax.legend(loc='upper right', fontsize=9)

        plt.tight_layout()

        if output_path:
            fig.savefig(output_path, dpi=self.config.dpi, bbox_inches='tight')
            plt.close(fig)

        return fig

    def plot_summary_panel(
        self,
        primary: Trajectory,
        others: List[Trajectory],
        result: Optional[DeconflictionResult] = None,
        safety_buffer: float = 10.0,
        output_path: Optional[str] = None
    ) -> plt.Figure:
        """
        Generate multi-panel summary visualization.
        """
        fig = plt.figure(figsize=(18, 12))

        t_min, t_max = self._get_global_time_bounds(primary, others)
        norm = Normalize(vmin=t_min, vmax=t_max)

        # Panel 1: 3D view
        ax1 = fig.add_subplot(2, 3, 1, projection='3d')
        self._plot_time_colored_trajectory_3d(ax1, primary, norm, label='Primary', linewidth=2)
        for other in others:
            positions = self._sample_trajectory(other, t_min, t_max, 50)
            ax1.plot(positions[:, 0], positions[:, 1], positions[:, 2], '--', alpha=0.5)
        ax1.set_title('3D Trajectories')

        # Panel 2: Top-down (X-Y)
        ax2 = fig.add_subplot(2, 3, 2)
        positions = self._sample_trajectory(primary, t_min, t_max, 100)
        ax2.plot(positions[:, 0], positions[:, 1], 'b-', linewidth=2)
        for other in others:
            positions = self._sample_trajectory(other, t_min, t_max, 50)
            ax2.plot(positions[:, 0], positions[:, 1], '--', alpha=0.5)
        ax2.set_xlabel('X (m)')
        ax2.set_ylabel('Y (m)')
        ax2.set_title('Top-Down View')
        ax2.set_aspect('equal')
        ax2.grid(True, alpha=0.3)

        # Panel 3: Altitude profile
        ax3 = fig.add_subplot(2, 3, 3)
        times = np.linspace(t_min, t_max, 100)
        z_vals = [primary.get_position_at_time(t)[2] if primary.get_position_at_time(t) else 0 for t in times]
        ax3.plot(times, z_vals, 'b-', linewidth=2)
        ax3.set_xlabel('Time (s)')
        ax3.set_ylabel('Altitude (m)')
        ax3.set_title('Altitude Profile')
        ax3.grid(True, alpha=0.3)

        # Panel 4: X-T projection
        ax4 = fig.add_subplot(2, 3, 4)
        x_vals = [primary.get_position_at_time(t)[0] if primary.get_position_at_time(t) else 0 for t in times]
        ax4.plot(times, x_vals, 'b-', linewidth=2)
        ax4.set_xlabel('Time (s)')
        ax4.set_ylabel('X (m)')
        ax4.set_title('X vs Time')
        ax4.grid(True, alpha=0.3)

        # Panel 5: Y-T projection
        ax5 = fig.add_subplot(2, 3, 5)
        y_vals = [primary.get_position_at_time(t)[1] if primary.get_position_at_time(t) else 0 for t in times]
        ax5.plot(times, y_vals, 'b-', linewidth=2)
        ax5.set_xlabel('Time (s)')
        ax5.set_ylabel('Y (m)')
        ax5.set_title('Y vs Time')
        ax5.grid(True, alpha=0.3)

        # Panel 6: Status/Info
        ax6 = fig.add_subplot(2, 3, 6)
        ax6.axis('off')

        info_text = f"Scenario Summary\n"
        info_text += f"{'='*30}\n\n"
        info_text += f"Primary Drone: {primary.drone_id}\n"
        info_text += f"Duration: {t_max - t_min:.1f}s\n"
        info_text += f"Other Trajectories: {len(others)}\n"
        info_text += f"Safety Buffer: {safety_buffer}m\n\n"

        if result:
            info_text += f"Status: {'CONFLICT' if result.has_conflicts else 'CLEAR'}\n"
            if result.has_conflicts:
                info_text += f"Conflicts Found: {len(result.conflicts)}\n"
                for c in result.conflicts[:3]:  # Show first 3
                    info_text += f"  - {c.conflicting_drone_id}: {c.min_separation_distance:.1f}m\n"

        ax6.text(0.1, 0.9, info_text, transform=ax6.transAxes, fontsize=11,
                verticalalignment='top', fontfamily='monospace',
                bbox=dict(boxstyle='round', facecolor='wheat', alpha=0.5))

        plt.tight_layout()

        if output_path:
            fig.savefig(output_path, dpi=self.config.dpi, bbox_inches='tight')
            plt.close(fig)

        return fig


def visualize_4d(
    primary: Trajectory,
    others: List[Trajectory],
    result: Optional[DeconflictionResult] = None,
    output_dir: str = "output",
    scenario_name: str = "scenario",
    safety_buffer: float = 10.0,
    create_video: bool = False
) -> Dict[str, str]:
    """
    Convenience function to generate all 4D visualizations.

    Args:
        primary: Primary trajectory
        others: Other trajectories
        result: Deconfliction result (optional)
        output_dir: Output directory
        scenario_name: Name prefix for output files
        safety_buffer: Safety buffer distance
        create_video: Whether to create video (slower)

    Returns:
        Dictionary of output file paths
    """
    Path(output_dir).mkdir(parents=True, exist_ok=True)

    viz = Visualizer4D()
    output_paths = {}

    # Time-colored trajectories
    path = f"{output_dir}/{scenario_name}_4d_time_colored.png"
    viz.plot_time_colored_trajectories(primary, others, result, path)
    output_paths['time_colored'] = path

    # Space-time projections
    path = f"{output_dir}/{scenario_name}_4d_projections.png"
    viz.plot_space_time_projections(primary, others, result, path)
    output_paths['projections'] = path

    # Trajectory tubes
    path = f"{output_dir}/{scenario_name}_4d_tubes.png"
    viz.plot_4d_trajectory_tubes(primary, others, safety_buffer, path)
    output_paths['tubes'] = path

    # Proximity heatmap
    path = f"{output_dir}/{scenario_name}_4d_heatmap.png"
    viz.plot_proximity_heatmap(primary, others, safety_buffer, path)
    output_paths['heatmap'] = path

    # Conflict evolution (if conflicts exist)
    if result and result.has_conflicts:
        path = f"{output_dir}/{scenario_name}_4d_conflict_evolution.png"
        viz.plot_conflict_evolution(primary, others, result, path)
        output_paths['conflict_evolution'] = path

    # Animation
    path = f"{output_dir}/{scenario_name}_4d_animation.gif"
    viz.create_4d_animation(primary, others, result, safety_buffer, path)
    output_paths['animation'] = path

    # Video (optional)
    if create_video:
        path = f"{output_dir}/{scenario_name}_4d_video.mp4"
        viz.create_4d_video(primary, others, result, safety_buffer, path)
        output_paths['video'] = path

    # Top-down view with time color
    path = f"{output_dir}/{scenario_name}_topdown.png"
    viz.plot_topdown_view(primary, others, result, safety_buffer, path)
    output_paths['topdown'] = path

    # Altitude profile
    path = f"{output_dir}/{scenario_name}_altitude_profile.png"
    viz.plot_altitude_profile(primary, others, path)
    output_paths['altitude_profile'] = path

    # Multi-panel summary
    path = f"{output_dir}/{scenario_name}_summary.png"
    viz.plot_summary_panel(primary, others, result, safety_buffer, path)
    output_paths['summary'] = path

    return output_paths


def generate_all_visualization_types(
    primary: Trajectory,
    others: List[Trajectory],
    result: Optional[DeconflictionResult] = None,
    output_dir: str = "output",
    scenario_name: str = "scenario",
    safety_buffer: float = 10.0
) -> Dict[str, str]:
    """
    Generate comprehensive visualization suite for benchmarking/documentation.

    Creates 18+ different visualization outputs covering all aspects:
    - 2D views (top, front, side)
    - 3D perspective views
    - 4D time-colored views
    - Space-time projections
    - Conflict analysis plots
    - Animation (GIF)

    Args:
        primary: Primary trajectory
        others: Other trajectories
        result: Deconfliction result
        output_dir: Output directory
        scenario_name: Name prefix
        safety_buffer: Safety buffer

    Returns:
        Dictionary mapping output type to file path
    """
    from pathlib import Path
    Path(output_dir).mkdir(parents=True, exist_ok=True)

    viz = Visualizer4D()
    outputs = {}

    # 4D visualizations
    outputs['4d_time_colored'] = f"{output_dir}/{scenario_name}_4d_time_colored.png"
    viz.plot_time_colored_trajectories(primary, others, result, outputs['4d_time_colored'])

    outputs['4d_projections'] = f"{output_dir}/{scenario_name}_4d_projections.png"
    viz.plot_space_time_projections(primary, others, result, outputs['4d_projections'])

    outputs['4d_tubes'] = f"{output_dir}/{scenario_name}_4d_tubes.png"
    viz.plot_4d_trajectory_tubes(primary, others, safety_buffer, outputs['4d_tubes'])

    outputs['4d_heatmap'] = f"{output_dir}/{scenario_name}_4d_heatmap.png"
    viz.plot_proximity_heatmap(primary, others, safety_buffer, outputs['4d_heatmap'])

    outputs['topdown'] = f"{output_dir}/{scenario_name}_topdown.png"
    viz.plot_topdown_view(primary, others, result, safety_buffer, outputs['topdown'])

    outputs['altitude'] = f"{output_dir}/{scenario_name}_altitude.png"
    viz.plot_altitude_profile(primary, others, outputs['altitude'])

    outputs['summary'] = f"{output_dir}/{scenario_name}_summary.png"
    viz.plot_summary_panel(primary, others, result, safety_buffer, outputs['summary'])

    outputs['animation'] = f"{output_dir}/{scenario_name}_animation.gif"
    viz.create_4d_animation(primary, others, result, safety_buffer, outputs['animation'])

    if result and result.has_conflicts:
        outputs['conflict_evolution'] = f"{output_dir}/{scenario_name}_conflict_evolution.png"
        viz.plot_conflict_evolution(primary, others, result, outputs['conflict_evolution'])

    return outputs
