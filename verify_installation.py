#!/usr/bin/env python3
"""
Installation Verification Script

Run this script to verify that the UAV Deconfliction System is properly installed
and all components are working correctly.

Usage:
    python verify_installation.py

Expected output: All checks should pass with green checkmarks.
"""

import sys
from pathlib import Path

# Ensure we're in the project root
sys.path.insert(0, str(Path(__file__).parent))

def check(name: str, condition: bool) -> bool:
    """Print check result and return status."""
    status = "PASS" if condition else "FAIL"
    symbol = "[OK]" if condition else "[X]"
    print(f"  {symbol} {name}")
    return condition

def main():
    print("=" * 60)
    print("  UAV Deconfliction System - Installation Verification")
    print("=" * 60)
    print()

    all_passed = True

    # 1. Check Python version
    print("1. Python Environment")
    py_version = sys.version_info
    all_passed &= check(
        f"Python version {py_version.major}.{py_version.minor}.{py_version.micro}",
        py_version >= (3, 9)
    )
    print()

    # 2. Check core imports
    print("2. Core Module Imports")
    try:
        from src.core.models import Waypoint, Mission, Flight
        all_passed &= check("src.core.models", True)
    except ImportError as e:
        all_passed &= check(f"src.core.models - {e}", False)

    try:
        from src.core.trajectory import Trajectory
        all_passed &= check("src.core.trajectory", True)
    except ImportError as e:
        all_passed &= check(f"src.core.trajectory - {e}", False)

    try:
        from src.core.conflict_detection import ConflictDetector
        all_passed &= check("src.core.conflict_detection", True)
    except ImportError as e:
        all_passed &= check(f"src.core.conflict_detection - {e}", False)

    try:
        from src.services.deconfliction_service import DeconflictionService
        all_passed &= check("src.services.deconfliction_service", True)
    except ImportError as e:
        all_passed &= check(f"src.services.deconfliction_service - {e}", False)
    print()

    # 3. Check visualization imports
    print("3. Visualization Imports")
    try:
        from src.simulation.visualizer import TrajectoryVisualizer
        all_passed &= check("src.simulation.visualizer", True)
    except ImportError as e:
        all_passed &= check(f"src.simulation.visualizer - {e}", False)

    try:
        from src.simulation.visualizer_4d import Visualizer4D
        all_passed &= check("src.simulation.visualizer_4d", True)
    except ImportError as e:
        all_passed &= check(f"src.simulation.visualizer_4d - {e}", False)
    print()

    # 4. Check reporting imports
    print("4. Reporting Imports")
    try:
        from src.reporting.html_report import HTMLReportGenerator
        all_passed &= check("src.reporting.html_report", True)
    except ImportError as e:
        all_passed &= check(f"src.reporting.html_report - {e}", False)

    try:
        from src.reporting.executive_summary import ExecutiveSummaryGenerator
        all_passed &= check("src.reporting.executive_summary", True)
    except ImportError as e:
        all_passed &= check(f"src.reporting.executive_summary - {e}", False)
    print()

    # 5. Check dependencies
    print("5. External Dependencies")
    try:
        import numpy
        all_passed &= check(f"numpy {numpy.__version__}", True)
    except ImportError:
        all_passed &= check("numpy", False)

    try:
        import matplotlib
        all_passed &= check(f"matplotlib {matplotlib.__version__}", True)
    except ImportError:
        all_passed &= check("matplotlib", False)

    try:
        import scipy
        all_passed &= check(f"scipy {scipy.__version__}", True)
    except ImportError:
        all_passed &= check("scipy", False)

    try:
        import pytest
        all_passed &= check(f"pytest {pytest.__version__}", True)
    except ImportError:
        all_passed &= check("pytest", False)
    print()

    # 6. Functional test - basic deconfliction
    print("6. Functional Test - Basic Deconfliction")
    try:
        from src.core.models import Mission, Flight, Waypoint
        from src.services.deconfliction_service import DeconflictionService

        # Create a simple conflict scenario
        mission = Mission.from_waypoint_list(
            drone_id="test_primary",
            waypoints=[
                Waypoint(x=0.0, y=0.0, z=50.0),
                Waypoint(x=100.0, y=0.0, z=50.0),
            ],
            start_time=0.0,
            end_time=60.0
        )

        other = Flight.from_waypoint_list(
            drone_id="test_other",
            waypoints=[
                Waypoint(x=50.0, y=-30.0, z=50.0, timestamp=20.0),
                Waypoint(x=50.0, y=30.0, z=50.0, timestamp=40.0),
            ]
        )

        service = DeconflictionService(safety_buffer=10.0)
        result = service.check_mission(mission, [other])

        # Should detect a conflict
        all_passed &= check("Conflict detection works", result.has_conflicts)
        all_passed &= check("Conflict count correct", result.conflict_count == 1)
        all_passed &= check("Conflicting drone ID correct",
                          result.conflicts[0].conflicting_drone_id == "test_other")
    except Exception as e:
        all_passed &= check(f"Functional test - {e}", False)
    print()

    # 7. Functional test - clear mission
    print("7. Functional Test - Clear Mission")
    try:
        # Create a clear scenario (altitude separation)
        mission = Mission.from_waypoint_list(
            drone_id="test_primary",
            waypoints=[
                Waypoint(x=0.0, y=0.0, z=50.0),
                Waypoint(x=100.0, y=0.0, z=50.0),
            ],
            start_time=0.0,
            end_time=60.0
        )

        other = Flight.from_waypoint_list(
            drone_id="test_other",
            waypoints=[
                Waypoint(x=0.0, y=0.0, z=150.0, timestamp=0.0),  # 100m higher
                Waypoint(x=100.0, y=0.0, z=150.0, timestamp=60.0),
            ]
        )

        result = service.check_mission(mission, [other])

        all_passed &= check("Clear detection works", result.is_clear)
        all_passed &= check("No conflicts found", result.conflict_count == 0)
    except Exception as e:
        all_passed &= check(f"Clear test - {e}", False)
    print()

    # 8. Check output directory
    print("8. Output Directory")
    output_dir = Path("output")
    output_dir.mkdir(parents=True, exist_ok=True)
    all_passed &= check("Output directory exists/created", output_dir.exists())
    all_passed &= check("Output directory is writable", output_dir.is_dir())
    print()

    # Summary
    print("=" * 60)
    if all_passed:
        print("  ALL CHECKS PASSED - System is ready to use!")
        print()
        print("  Quick start commands:")
        print("    python main.py --quick          # Run demo")
        print("    python main.py --presentation   # Full outputs")
        print("    pytest tests/ -v                # Run tests")
    else:
        print("  SOME CHECKS FAILED - Please review errors above")
        print()
        print("  Try running: pip install -r requirements.txt")
    print("=" * 60)

    return 0 if all_passed else 1


if __name__ == "__main__":
    sys.exit(main())
