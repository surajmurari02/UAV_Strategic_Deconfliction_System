"""
Unit tests for the utilities module.

Tests path generation, scenario I/O, and helper functions.
"""

import pytest
import tempfile
import json
import math
from pathlib import Path


class TestPathGeneration:
    """Tests for path generation functions."""

    def test_generate_straight_path(self):
        """Test straight path generation."""
        from src.utils.helpers import generate_straight_path

        path = generate_straight_path((0, 0, 50), (100, 0, 50), num_waypoints=3)

        assert len(path) == 3
        assert path[0].x == 0
        assert path[0].y == 0
        assert path[1].x == 50
        assert path[2].x == 100
        # All at same altitude
        assert all(wp.z == 50 for wp in path)

    def test_generate_straight_path_3d(self):
        """Test straight path with altitude change."""
        from src.utils.helpers import generate_straight_path

        path = generate_straight_path((0, 0, 0), (100, 100, 100), num_waypoints=5)

        assert len(path) == 5
        assert path[0].z == 0
        assert path[2].z == 50
        assert path[4].z == 100

    def test_generate_circular_path(self):
        """Test circular path generation."""
        from src.utils.helpers import generate_circular_path

        path = generate_circular_path((100, 100, 50), radius=50, num_waypoints=8)

        assert len(path) == 8

        # All points should be on the circle (distance from center = radius)
        for wp in path:
            distance = math.sqrt((wp.x - 100)**2 + (wp.y - 100)**2)
            assert abs(distance - 50) < 0.01

        # All at same altitude
        assert all(wp.z == 50 for wp in path)

    def test_generate_circular_path_clockwise(self):
        """Test clockwise circular path."""
        from src.utils.helpers import generate_circular_path

        path_ccw = generate_circular_path((0, 0, 50), radius=10, num_waypoints=4, clockwise=False)
        path_cw = generate_circular_path((0, 0, 50), radius=10, num_waypoints=4, clockwise=True)

        # Should be different directions
        assert path_ccw[1].y != path_cw[1].y

    def test_generate_helix_path(self):
        """Test helix (spiral) path generation."""
        from src.utils.helpers import generate_helix_path

        path = generate_helix_path((0, 0, 0), radius=20, height=100, num_waypoints=10, turns=2)

        assert len(path) == 10

        # Should start at z=0 and end at z=100
        assert path[0].z == 0
        assert path[-1].z == 100

        # Should spiral (x, y should vary)
        x_values = [wp.x for wp in path]
        assert max(x_values) != min(x_values)

    def test_generate_helix_descending(self):
        """Test descending helix."""
        from src.utils.helpers import generate_helix_path

        path = generate_helix_path((0, 0, 100), radius=10, height=100,
                                    num_waypoints=5, ascending=False)

        assert path[0].z == 100
        assert path[-1].z == 0

    def test_generate_figure_eight_path(self):
        """Test figure-eight path generation."""
        from src.utils.helpers import generate_figure_eight_path

        path = generate_figure_eight_path((500, 500, 75), width=200, height=100, num_waypoints=16)

        assert len(path) == 16

        # All at same altitude
        assert all(wp.z == 75 for wp in path)

        # Should have variation in both x and y
        x_values = [wp.x for wp in path]
        y_values = [wp.y for wp in path]
        assert max(x_values) - min(x_values) > 10  # Has width
        assert max(y_values) - min(y_values) > 5   # Has height

    def test_generate_grid_survey_path(self):
        """Test grid survey (lawn-mower) path generation."""
        from src.utils.helpers import generate_grid_survey_path

        path = generate_grid_survey_path((0, 0, 100), width=100, length=50, num_passes=3)

        # 3 passes = 6 waypoints (2 per pass)
        assert len(path) == 6

        # All at same altitude
        assert all(wp.z == 100 for wp in path)

        # Should have lawn-mower pattern
        # First pass: forward
        assert path[0].y == 0
        assert path[1].y == 50
        # Second pass: backward
        assert path[2].y == 50
        assert path[3].y == 0


class TestScenarioIO:
    """Tests for scenario load/save functions."""

    def test_save_and_load_scenario(self):
        """Test saving and loading a scenario."""
        from src.utils.helpers import save_scenario, load_scenario, create_mission
        from src.core.models import Flight, Waypoint

        # Create a mission
        mission = create_mission(
            "test_drone",
            [(0, 0, 50), (100, 100, 50)],
            start_time=0.0,
            end_time=60.0
        )

        # Create flights
        flights = [
            Flight(
                drone_id="other_1",
                waypoints=[
                    Waypoint(50, 0, 50, timestamp=10.0),
                    Waypoint(50, 100, 50, timestamp=30.0)
                ]
            )
        ]

        with tempfile.TemporaryDirectory() as tmpdir:
            path = Path(tmpdir) / "test_scenario.json"

            # Save
            save_scenario(str(path), mission, flights,
                          name="Test Scenario", description="A test")

            # Load
            loaded_mission, loaded_flights = load_scenario(str(path))

            assert loaded_mission.drone_id == "test_drone"
            assert len(loaded_mission.waypoints) == 2
            assert loaded_mission.start_time == 0.0
            assert loaded_mission.end_time == 60.0

            assert len(loaded_flights) == 1
            assert loaded_flights[0].drone_id == "other_1"

    def test_load_scenario_file_structure(self):
        """Test that saved file has correct structure."""
        from src.utils.helpers import save_scenario, create_mission
        from src.core.models import Flight, Waypoint

        mission = create_mission("drone_1", [(0, 0, 50)], 0.0, 30.0)
        flights = []

        with tempfile.TemporaryDirectory() as tmpdir:
            path = Path(tmpdir) / "test.json"
            save_scenario(str(path), mission, flights, name="Test", description="Desc")

            # Check file content
            with open(path) as f:
                data = json.load(f)

            assert 'name' in data
            assert 'description' in data
            assert 'created_at' in data
            assert 'primary' in data
            assert 'others' in data


class TestMissionHelpers:
    """Tests for mission helper functions."""

    def test_create_mission(self):
        """Test mission creation helper."""
        from src.utils.helpers import create_mission

        mission = create_mission(
            "drone_001",
            [(0, 0, 50), (100, 0, 50), (100, 100, 50)],
            start_time=0.0,
            end_time=120.0
        )

        assert mission.drone_id == "drone_001"
        assert len(mission.waypoints) == 3
        assert mission.start_time == 0.0
        assert mission.end_time == 120.0

    def test_calculate_mission_stats(self):
        """Test mission statistics calculation."""
        from src.utils.helpers import calculate_mission_stats, create_mission

        # Simple straight mission
        mission = create_mission(
            "drone_1",
            [(0, 0, 50), (100, 0, 50)],
            start_time=0.0,
            end_time=10.0
        )

        stats = calculate_mission_stats(mission)

        assert stats['total_distance_m'] == 100.0
        assert stats['horizontal_distance_m'] == 100.0
        assert stats['vertical_distance_m'] == 0.0
        assert stats['num_waypoints'] == 2
        assert stats['duration_s'] == 10.0
        assert stats['average_speed_ms'] == 10.0  # 100m / 10s

    def test_calculate_mission_stats_3d(self):
        """Test mission stats with altitude change."""
        from src.utils.helpers import calculate_mission_stats, create_mission

        mission = create_mission(
            "drone_1",
            [(0, 0, 0), (30, 40, 0), (30, 40, 100)],  # 50m horizontal, then 100m up
            start_time=0.0,
            end_time=30.0
        )

        stats = calculate_mission_stats(mission)

        assert abs(stats['horizontal_distance_m'] - 50.0) < 0.01  # 3-4-5 triangle
        assert stats['vertical_distance_m'] == 100.0
        assert stats['max_altitude_m'] == 100.0
        assert stats['min_altitude_m'] == 0.0
        assert stats['altitude_range_m'] == 100.0


class TestExportFunctions:
    """Tests for export functions."""

    def test_export_results_csv(self):
        """Test CSV export of results."""
        from src.utils.helpers import export_results_csv

        results = [
            {
                'scenario_name': 'Test 1',
                'passed': True,
                'result': {
                    'status': 'CLEAR',
                    'is_clear': True,
                    'conflict_count': 0,
                    'checked_flights': 3,
                    'conflicts': [],
                    'performance': {'execution_time_ms': 5.2}
                }
            },
            {
                'scenario_name': 'Test 2',
                'passed': True,
                'result': {
                    'status': 'CONFLICT',
                    'is_clear': False,
                    'conflict_count': 1,
                    'checked_flights': 2,
                    'conflicts': [
                        {'conflicting_drone_id': 'drone_2', 'conflict_time_start': 10.0}
                    ],
                    'performance': {'execution_time_ms': 3.1}
                }
            }
        ]

        with tempfile.TemporaryDirectory() as tmpdir:
            path = Path(tmpdir) / "results.csv"
            export_results_csv(results, str(path))

            assert path.exists()

            # Check content
            with open(path) as f:
                content = f.read()

            assert 'Test 1' in content
            assert 'Test 2' in content
            assert 'CLEAR' in content
            assert 'CONFLICT' in content


class TestUtilsIntegration:
    """Integration tests combining multiple utilities."""

    def test_path_to_mission_workflow(self):
        """Test generating a path and using it in a mission."""
        from src.utils.helpers import generate_circular_path, calculate_mission_stats
        from src.core.models import Mission

        # Generate a circular patrol path
        path = generate_circular_path((500, 500, 100), radius=100, num_waypoints=8)

        # Create mission from path
        mission = Mission(
            drone_id="patrol_drone",
            waypoints=path,
            start_time=0.0,
            end_time=120.0
        )

        # Calculate stats
        stats = calculate_mission_stats(mission)

        # Circular path with 8 points is an octagon inscribed in circle
        # Octagon perimeter = 8 * side, where side = 2*r*sin(pi/8)
        # Perimeter ≈ 8 * 2 * 100 * sin(pi/8) ≈ 612
        # But our path doesn't close (7 segments, not 8)
        # So expected ≈ 7/8 * 612 ≈ 535
        assert stats['total_distance_m'] > 500
        assert stats['total_distance_m'] < 700

    def test_full_scenario_workflow(self):
        """Test creating, saving, loading, and analyzing a scenario."""
        from src.utils.helpers import (
            generate_straight_path,
            save_scenario,
            load_scenario,
            calculate_mission_stats
        )
        from src.core.models import Mission, Flight, Waypoint
        from src.services.deconfliction_service import DeconflictionService

        # Create primary mission
        primary_path = generate_straight_path((0, 0, 50), (200, 0, 50), num_waypoints=3)
        primary = Mission("delivery", primary_path, 0.0, 60.0)

        # Create other flight with timestamped waypoints
        other_waypoints = [
            Waypoint(100, -30, 50, timestamp=10.0),
            Waypoint(100, 30, 50, timestamp=30.0),
            Waypoint(100, -30, 50, timestamp=50.0)
        ]
        other = Flight("patrol", other_waypoints)

        with tempfile.TemporaryDirectory() as tmpdir:
            # Save scenario
            path = Path(tmpdir) / "scenario.json"
            save_scenario(str(path), primary, [other], name="Test", description="Integration test")

            # Load scenario
            loaded_primary, loaded_others = load_scenario(str(path))

            # Run deconfliction
            service = DeconflictionService(safety_buffer=10.0)
            result = service.check_mission(loaded_primary, loaded_others)

            # Should have a result
            assert result is not None
            # Stats should be calculable
            stats = calculate_mission_stats(loaded_primary)
            assert stats['total_distance_m'] == 200.0
