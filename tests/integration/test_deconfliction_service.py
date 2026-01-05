"""
Integration tests for the Deconfliction Service.

These tests verify the full workflow from mission/flight input
through to deconfliction results.
"""

import pytest
import json

from src.core.models import Mission, Flight, Waypoint, DeconflictionStatus
from src.services.deconfliction_service import (
    DeconflictionService, ServiceConfig, create_service,
    get_default_service, check_mission
)
from src.simulation.scenario_generator import ScenarioGenerator


class TestServiceConfiguration:
    """Tests for service configuration."""

    def test_default_service(self):
        """Test default service creation."""
        service = DeconflictionService()
        assert service.safety_buffer == 10.0
        assert service.time_resolution == 0.1

    def test_custom_service(self):
        """Test service with custom parameters."""
        service = DeconflictionService(safety_buffer=20.0, time_resolution=0.5)
        assert service.safety_buffer == 20.0
        assert service.time_resolution == 0.5

    def test_service_from_config(self):
        """Test service creation from config object."""
        config = ServiceConfig(safety_buffer=15.0, time_resolution=0.2)
        service = DeconflictionService(config=config)
        assert service.safety_buffer == 15.0
        assert service.time_resolution == 0.2

    def test_factory_function(self):
        """Test factory function."""
        service = create_service(safety_buffer=25.0)
        assert service.safety_buffer == 25.0

    def test_default_service_singleton(self):
        """Test default service returns same instance."""
        s1 = get_default_service()
        s2 = get_default_service()
        assert s1 is s2


class TestClearMissionScenarios:
    """Tests for scenarios that should be CLEAR."""

    def test_clear_separated_flights(self):
        """Test mission with well-separated flights returns CLEAR."""
        service = DeconflictionService(safety_buffer=10.0)

        primary = Mission.from_waypoint_list(
            drone_id="primary",
            waypoints=[
                Waypoint(x=0.0, y=0.0, z=50.0),
                Waypoint(x=100.0, y=0.0, z=50.0),
            ],
            start_time=0.0,
            end_time=60.0
        )

        others = [
            Flight.from_waypoint_list(
                drone_id="other",
                waypoints=[
                    Waypoint(x=0.0, y=200.0, z=50.0, timestamp=0.0),
                    Waypoint(x=100.0, y=200.0, z=50.0, timestamp=60.0),
                ]
            )
        ]

        result = service.check_mission(primary, others)

        assert result.status == DeconflictionStatus.CLEAR
        assert result.is_clear
        assert not result.has_conflicts
        assert result.conflict_count == 0
        assert result.checked_flights == 1

    def test_clear_temporal_separation(self):
        """Test mission with temporal separation returns CLEAR."""
        service = DeconflictionService(safety_buffer=10.0)

        primary = Mission.from_waypoint_list(
            drone_id="primary",
            waypoints=[
                Waypoint(x=0.0, y=0.0, z=50.0),
                Waypoint(x=100.0, y=0.0, z=50.0),
            ],
            start_time=0.0,
            end_time=60.0
        )

        # Same path but different time
        others = [
            Flight.from_waypoint_list(
                drone_id="other",
                waypoints=[
                    Waypoint(x=0.0, y=0.0, z=50.0, timestamp=120.0),
                    Waypoint(x=100.0, y=0.0, z=50.0, timestamp=180.0),
                ]
            )
        ]

        result = service.check_mission(primary, others)
        assert result.is_clear

    def test_clear_altitude_separation(self):
        """Test mission with altitude separation returns CLEAR."""
        service = DeconflictionService(safety_buffer=10.0)

        primary = Mission.from_waypoint_list(
            drone_id="primary",
            waypoints=[
                Waypoint(x=0.0, y=0.0, z=50.0),
                Waypoint(x=100.0, y=0.0, z=50.0),
            ],
            start_time=0.0,
            end_time=60.0
        )

        # Same XY path but 30m higher (>10m buffer)
        others = [
            Flight.from_waypoint_list(
                drone_id="other",
                waypoints=[
                    Waypoint(x=0.0, y=0.0, z=80.0, timestamp=0.0),
                    Waypoint(x=100.0, y=0.0, z=80.0, timestamp=60.0),
                ]
            )
        ]

        result = service.check_mission(primary, others)
        assert result.is_clear


class TestConflictScenarios:
    """Tests for scenarios that should detect CONFLICT."""

    def test_conflict_head_on(self):
        """Test head-on collision detection."""
        service = DeconflictionService(safety_buffer=10.0)

        primary = Mission.from_waypoint_list(
            drone_id="primary",
            waypoints=[
                Waypoint(x=0.0, y=0.0, z=50.0),
                Waypoint(x=100.0, y=0.0, z=50.0),
            ],
            start_time=0.0,
            end_time=60.0
        )

        others = [
            Flight.from_waypoint_list(
                drone_id="other",
                waypoints=[
                    Waypoint(x=100.0, y=0.0, z=50.0, timestamp=0.0),
                    Waypoint(x=0.0, y=0.0, z=50.0, timestamp=60.0),
                ]
            )
        ]

        result = service.check_mission(primary, others)

        assert result.status == DeconflictionStatus.CONFLICT
        assert result.has_conflicts
        assert result.conflict_count >= 1
        assert "other" in result.conflicting_drone_ids

    def test_conflict_crossing_paths(self):
        """Test crossing path detection."""
        service = DeconflictionService(safety_buffer=10.0)

        primary = Mission.from_waypoint_list(
            drone_id="primary",
            waypoints=[
                Waypoint(x=0.0, y=0.0, z=50.0),
                Waypoint(x=100.0, y=100.0, z=50.0),
            ],
            start_time=0.0,
            end_time=60.0
        )

        others = [
            Flight.from_waypoint_list(
                drone_id="crossing",
                waypoints=[
                    Waypoint(x=0.0, y=100.0, z=50.0, timestamp=0.0),
                    Waypoint(x=100.0, y=0.0, z=50.0, timestamp=60.0),
                ]
            )
        ]

        result = service.check_mission(primary, others)
        assert result.has_conflicts

    def test_conflict_multiple_drones(self):
        """Test conflicts with multiple drones."""
        service = DeconflictionService(safety_buffer=10.0)

        primary = Mission.from_waypoint_list(
            drone_id="primary",
            waypoints=[
                Waypoint(x=0.0, y=0.0, z=50.0),
                Waypoint(x=200.0, y=0.0, z=50.0),
            ],
            start_time=0.0,
            end_time=120.0
        )

        others = [
            # First conflict at x=50
            Flight.from_waypoint_list(
                drone_id="drone1",
                waypoints=[
                    Waypoint(x=50.0, y=-20.0, z=50.0, timestamp=20.0),
                    Waypoint(x=50.0, y=20.0, z=50.0, timestamp=40.0),
                ]
            ),
            # Second conflict at x=150
            Flight.from_waypoint_list(
                drone_id="drone2",
                waypoints=[
                    Waypoint(x=150.0, y=-20.0, z=50.0, timestamp=80.0),
                    Waypoint(x=150.0, y=20.0, z=50.0, timestamp=100.0),
                ]
            ),
        ]

        result = service.check_mission(primary, others)

        assert result.has_conflicts
        assert "drone1" in result.conflicting_drone_ids
        assert "drone2" in result.conflicting_drone_ids
        assert result.checked_flights == 2


class TestJSONInterface:
    """Tests for JSON-based API."""

    def test_json_dict_interface(self):
        """Test check_mission_json with dictionaries."""
        service = DeconflictionService(safety_buffer=10.0)

        primary_dict = {
            "drone_id": "primary",
            "waypoints": [
                {"x": 0.0, "y": 0.0, "z": 50.0},
                {"x": 100.0, "y": 0.0, "z": 50.0},
            ],
            "start_time": 0.0,
            "end_time": 60.0
        }

        other_dicts = [
            {
                "drone_id": "other",
                "waypoints": [
                    {"x": 100.0, "y": 0.0, "z": 50.0, "timestamp": 0.0},
                    {"x": 0.0, "y": 0.0, "z": 50.0, "timestamp": 60.0},
                ]
            }
        ]

        result = service.check_mission_json(primary_dict, other_dicts)

        assert result["status"] == "CONFLICT"
        assert "conflicts" in result
        assert len(result["conflicts"]) > 0

    def test_json_string_interface(self):
        """Test check_mission_json_string with JSON strings."""
        service = DeconflictionService(safety_buffer=10.0)

        primary_json = json.dumps({
            "drone_id": "primary",
            "waypoints": [
                {"x": 0.0, "y": 0.0, "z": 50.0},
                {"x": 100.0, "y": 100.0, "z": 50.0},
            ],
            "start_time": 0.0,
            "end_time": 60.0
        })

        others_json = json.dumps([
            {
                "drone_id": "safe",
                "waypoints": [
                    {"x": 500.0, "y": 500.0, "z": 50.0, "timestamp": 0.0},
                    {"x": 600.0, "y": 500.0, "z": 50.0, "timestamp": 60.0},
                ]
            }
        ])

        result_json = service.check_mission_json_string(primary_json, others_json)
        result = json.loads(result_json)

        assert result["status"] == "CLEAR"


class TestResultSerialization:
    """Tests for result serialization."""

    def test_result_to_dict(self):
        """Test that results are JSON-serializable."""
        service = DeconflictionService(safety_buffer=10.0)

        primary = Mission.from_waypoint_list(
            drone_id="primary",
            waypoints=[Waypoint(x=0.0, y=0.0), Waypoint(x=100.0, y=0.0)],
            start_time=0.0,
            end_time=60.0
        )

        others = [
            Flight.from_waypoint_list(
                drone_id="other",
                waypoints=[
                    Waypoint(x=50.0, y=0.0, timestamp=0.0),
                    Waypoint(x=50.0, y=0.0, timestamp=60.0),
                ]
            )
        ]

        result = service.check_mission(primary, others)
        result_dict = result.to_dict()

        # Should be JSON serializable
        json_str = json.dumps(result_dict)
        assert len(json_str) > 0

        # Round trip
        parsed = json.loads(json_str)
        assert parsed["status"] == result.status.value
        assert parsed["checked_flights"] == result.checked_flights


class TestDeterminism:
    """Tests for deterministic behavior."""

    def test_same_input_same_output(self):
        """Test that same inputs produce same outputs."""
        service = DeconflictionService(safety_buffer=10.0)

        primary = Mission.from_waypoint_list(
            drone_id="primary",
            waypoints=[Waypoint(x=0.0, y=0.0), Waypoint(x=100.0, y=100.0)],
            start_time=0.0,
            end_time=60.0
        )

        others = [
            Flight.from_waypoint_list(
                drone_id="other",
                waypoints=[
                    Waypoint(x=0.0, y=100.0, timestamp=0.0),
                    Waypoint(x=100.0, y=0.0, timestamp=60.0),
                ]
            )
        ]

        # Run multiple times
        results = [service.check_mission(primary, others) for _ in range(5)]

        # All results should be identical
        for r in results[1:]:
            assert r.status == results[0].status
            assert r.conflict_count == results[0].conflict_count
            assert len(r.conflicts) == len(results[0].conflicts)

            if r.conflicts:
                for c1, c2 in zip(r.conflicts, results[0].conflicts):
                    assert c1.conflict_time_start == c2.conflict_time_start
                    assert c1.conflicting_drone_id == c2.conflicting_drone_id


class TestValidation:
    """Tests for input validation."""

    def test_validate_valid_mission(self):
        """Test validation of a valid mission."""
        service = DeconflictionService()
        mission = Mission.from_waypoint_list(
            drone_id="test",
            waypoints=[Waypoint(x=0.0, y=0.0), Waypoint(x=100.0, y=0.0)],
            start_time=0.0,
            end_time=60.0
        )
        errors = service.validate_mission(mission)
        assert len(errors) == 0

    def test_validate_valid_flight(self):
        """Test validation of a valid flight."""
        service = DeconflictionService()
        flight = Flight.from_waypoint_list(
            drone_id="test",
            waypoints=[
                Waypoint(x=0.0, y=0.0, timestamp=0.0),
                Waypoint(x=100.0, y=0.0, timestamp=60.0),
            ]
        )
        errors = service.validate_flight(flight)
        assert len(errors) == 0


class TestStatusSummary:
    """Tests for human-readable summaries."""

    def test_clear_summary(self):
        """Test summary generation for CLEAR result."""
        service = DeconflictionService()

        primary = Mission.from_waypoint_list(
            drone_id="test_drone",
            waypoints=[Waypoint(x=0.0, y=0.0), Waypoint(x=100.0, y=0.0)],
            start_time=0.0,
            end_time=60.0
        )

        result = service.check_mission(primary, [])
        summary = service.get_status_summary(result)

        assert "test_drone" in summary
        assert "CLEAR" in summary
        assert "No conflicts" in summary

    def test_conflict_summary(self):
        """Test summary generation for CONFLICT result."""
        service = DeconflictionService()

        primary = Mission.from_waypoint_list(
            drone_id="test_drone",
            waypoints=[Waypoint(x=0.0, y=0.0), Waypoint(x=100.0, y=0.0)],
            start_time=0.0,
            end_time=60.0
        )

        others = [
            Flight.from_waypoint_list(
                drone_id="conflict_drone",
                waypoints=[
                    Waypoint(x=50.0, y=0.0, timestamp=0.0),
                    Waypoint(x=50.0, y=0.0, timestamp=60.0),
                ]
            )
        ]

        result = service.check_mission(primary, others)
        summary = service.get_status_summary(result)

        assert "CONFLICT" in summary
        assert "conflict_drone" in summary


class TestScenarioGeneratorIntegration:
    """Tests using the scenario generator."""

    def test_all_scenarios_match_expectations(self):
        """Test that all generated scenarios produce expected results."""
        service = DeconflictionService(safety_buffer=10.0)
        generator = ScenarioGenerator(safety_buffer=10.0)

        scenarios = generator.get_all_scenarios()

        for scenario in scenarios:
            result = service.check_mission(
                scenario.primary_mission,
                scenario.other_flights
            )

            expected_status = "CLEAR" if scenario.expected_clear else "CONFLICT"
            actual_status = result.status.value

            assert actual_status == expected_status, (
                f"Scenario '{scenario.name}' failed: "
                f"expected {expected_status}, got {actual_status}"
            )


class TestConvenienceFunction:
    """Tests for module-level convenience function."""

    def test_check_mission_function(self):
        """Test the module-level check_mission function."""
        primary = Mission.from_waypoint_list(
            drone_id="primary",
            waypoints=[Waypoint(x=0.0, y=0.0), Waypoint(x=100.0, y=0.0)],
            start_time=0.0,
            end_time=60.0
        )

        others = [
            Flight.from_waypoint_list(
                drone_id="other",
                waypoints=[
                    Waypoint(x=50.0, y=0.0, timestamp=0.0),
                    Waypoint(x=50.0, y=0.0, timestamp=60.0),
                ]
            )
        ]

        result = check_mission(primary, others, safety_buffer=10.0)
        assert result.has_conflicts
