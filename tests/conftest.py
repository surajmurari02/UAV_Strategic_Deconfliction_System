"""
Pytest configuration for UAV Deconfliction System tests.
"""

import sys
from pathlib import Path

# Add project root to Python path
project_root = Path(__file__).parent.parent
sys.path.insert(0, str(project_root))


# Shared fixtures can be added here
import pytest

from src.core.models import Waypoint, Mission, Flight
from src.services.deconfliction_service import DeconflictionService


@pytest.fixture
def default_service():
    """Provide a default configured deconfliction service."""
    return DeconflictionService(safety_buffer=10.0, time_resolution=0.1)


@pytest.fixture
def simple_mission():
    """Provide a simple test mission."""
    return Mission.from_waypoint_list(
        drone_id="test_primary",
        waypoints=[
            Waypoint(x=0.0, y=0.0, z=50.0),
            Waypoint(x=100.0, y=0.0, z=50.0),
        ],
        start_time=0.0,
        end_time=60.0
    )


@pytest.fixture
def conflicting_flight():
    """Provide a flight that conflicts with simple_mission."""
    return Flight.from_waypoint_list(
        drone_id="conflicting_drone",
        waypoints=[
            Waypoint(x=50.0, y=-20.0, z=50.0, timestamp=20.0),
            Waypoint(x=50.0, y=20.0, z=50.0, timestamp=40.0),
        ]
    )


@pytest.fixture
def safe_flight():
    """Provide a flight that does not conflict with simple_mission."""
    return Flight.from_waypoint_list(
        drone_id="safe_drone",
        waypoints=[
            Waypoint(x=0.0, y=100.0, z=50.0, timestamp=0.0),
            Waypoint(x=100.0, y=100.0, z=50.0, timestamp=60.0),
        ]
    )
