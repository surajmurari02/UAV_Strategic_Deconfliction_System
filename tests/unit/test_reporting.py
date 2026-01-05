"""
Unit tests for the reporting module.

Tests HTML report generation and executive summary dashboard creation.
"""

import pytest
import tempfile
from pathlib import Path


class TestHTMLReportGenerator:
    """Tests for HTMLReportGenerator."""

    def test_import(self):
        """Test module can be imported."""
        from src.reporting.html_report import HTMLReportGenerator, ReportConfig
        assert HTMLReportGenerator is not None
        assert ReportConfig is not None

    def test_config_defaults(self):
        """Test default configuration values."""
        from src.reporting.html_report import ReportConfig
        config = ReportConfig()
        assert config.title == "UAV Deconfliction Report"
        assert config.include_animations is True
        assert config.theme == "professional"

    def test_custom_config(self):
        """Test custom configuration."""
        from src.reporting.html_report import ReportConfig
        config = ReportConfig(
            title="Custom Report",
            company_name="Test Corp",
            include_metrics=False
        )
        assert config.title == "Custom Report"
        assert config.company_name == "Test Corp"
        assert config.include_metrics is False

    def test_generate_empty_report(self):
        """Test generating report with empty results."""
        from src.reporting.html_report import HTMLReportGenerator

        generator = HTMLReportGenerator()

        with tempfile.TemporaryDirectory() as tmpdir:
            output_path = Path(tmpdir) / "test_report.html"
            result = generator.generate_report([], str(output_path))

            assert Path(result).exists()
            content = Path(result).read_text()
            assert "<!DOCTYPE html>" in content
            assert "UAV Deconfliction Report" in content

    def test_generate_report_with_results(self):
        """Test generating report with scenario results."""
        from src.reporting.html_report import HTMLReportGenerator

        generator = HTMLReportGenerator()

        results = [
            {
                "scenario_name": "Test Scenario 1",
                "description": "A test scenario",
                "passed": True,
                "result": {
                    "is_clear": True,
                    "conflict_count": 0,
                    "conflicts": []
                }
            },
            {
                "scenario_name": "Test Scenario 2",
                "description": "A conflict scenario",
                "passed": True,
                "result": {
                    "is_clear": False,
                    "conflict_count": 1,
                    "conflicts": [{
                        "conflicting_drone_id": "drone_002",
                        "conflict_time_start": 10.0,
                        "conflict_time_end": 15.0,
                        "conflict_location": [100, 50, 30],
                        "min_separation_distance": 5.5
                    }]
                }
            }
        ]

        with tempfile.TemporaryDirectory() as tmpdir:
            output_path = Path(tmpdir) / "test_report.html"
            result = generator.generate_report(results, str(output_path))

            content = Path(result).read_text()
            assert "Test Scenario 1" in content
            assert "Test Scenario 2" in content
            assert "CONFLICT" in content or "Conflict" in content

    def test_css_included(self):
        """Test that CSS styles are included in output."""
        from src.reporting.html_report import HTMLReportGenerator

        generator = HTMLReportGenerator()

        with tempfile.TemporaryDirectory() as tmpdir:
            output_path = Path(tmpdir) / "test_report.html"
            generator.generate_report([], str(output_path))

            content = Path(output_path).read_text()
            assert "<style>" in content
            assert "font-family" in content

    def test_javascript_included(self):
        """Test that JavaScript is included in output."""
        from src.reporting.html_report import HTMLReportGenerator

        generator = HTMLReportGenerator()

        with tempfile.TemporaryDirectory() as tmpdir:
            output_path = Path(tmpdir) / "test_report.html"
            generator.generate_report([], str(output_path))

            content = Path(output_path).read_text()
            assert "<script>" in content


class TestExecutiveSummaryGenerator:
    """Tests for ExecutiveSummaryGenerator."""

    def test_import(self):
        """Test module can be imported."""
        from src.reporting.executive_summary import ExecutiveSummaryGenerator, SummaryConfig
        assert ExecutiveSummaryGenerator is not None
        assert SummaryConfig is not None

    def test_config_defaults(self):
        """Test default configuration values."""
        from src.reporting.executive_summary import SummaryConfig
        config = SummaryConfig()
        assert config.figsize == (16, 10)
        assert config.dpi == 150
        assert config.title == "UAV Deconfliction Analysis"

    def test_generate_dashboard_empty(self):
        """Test generating dashboard with empty results."""
        from src.reporting.executive_summary import ExecutiveSummaryGenerator

        generator = ExecutiveSummaryGenerator()

        with tempfile.TemporaryDirectory() as tmpdir:
            output_path = Path(tmpdir) / "dashboard.png"
            result = generator.generate_dashboard([], str(output_path))

            assert Path(result).exists()
            assert Path(result).stat().st_size > 0

    def test_generate_dashboard_with_results(self):
        """Test generating dashboard with scenario results."""
        from src.reporting.executive_summary import ExecutiveSummaryGenerator

        generator = ExecutiveSummaryGenerator()

        results = [
            {
                "scenario_name": "Clear Scenario",
                "passed": True,
                "result": {"is_clear": True}
            },
            {
                "scenario_name": "Conflict Scenario",
                "passed": True,
                "result": {"is_clear": False}
            },
            {
                "scenario_name": "Another Clear",
                "passed": True,
                "result": {"is_clear": True}
            }
        ]

        with tempfile.TemporaryDirectory() as tmpdir:
            output_path = Path(tmpdir) / "dashboard.png"
            result = generator.generate_dashboard(results, str(output_path))

            assert Path(result).exists()
            # Check file is a valid PNG (starts with PNG signature)
            with open(result, 'rb') as f:
                header = f.read(8)
                assert header[:4] == b'\x89PNG'

    def test_generate_multi_page_report(self):
        """Test generating multiple report pages."""
        from src.reporting.executive_summary import ExecutiveSummaryGenerator

        generator = ExecutiveSummaryGenerator()

        results = [
            {
                "scenario_name": "Scenario 1",
                "passed": True,
                "result": {
                    "is_clear": True,
                    "performance": {
                        "execution_time_ms": 5.2,
                        "speedup_factor": 12.5
                    }
                }
            }
        ]

        with tempfile.TemporaryDirectory() as tmpdir:
            paths = generator.generate_multi_page_report(
                results,
                tmpdir,
                prefix="test_report"
            )

            assert len(paths) >= 1
            for path in paths:
                assert Path(path).exists()

    def test_custom_colors(self):
        """Test custom color configuration."""
        from src.reporting.executive_summary import ExecutiveSummaryGenerator, SummaryConfig

        config = SummaryConfig(
            primary_color="#ff0000",
            success_color="#00ff00",
            danger_color="#0000ff"
        )

        generator = ExecutiveSummaryGenerator(config)

        with tempfile.TemporaryDirectory() as tmpdir:
            output_path = Path(tmpdir) / "dashboard.png"
            result = generator.generate_dashboard([], str(output_path))
            assert Path(result).exists()


class TestReportingIntegration:
    """Integration tests for reporting with real deconfliction results."""

    def test_full_report_workflow(self):
        """Test complete reporting workflow."""
        from src.reporting.html_report import HTMLReportGenerator
        from src.reporting.executive_summary import ExecutiveSummaryGenerator
        from src.services.deconfliction_service import DeconflictionService
        from src.core.models import Mission, Flight, Waypoint

        # Create a simple scenario
        mission = Mission.from_waypoint_list(
            drone_id="primary",
            waypoints=[
                Waypoint(0, 0, 50),
                Waypoint(100, 100, 50)
            ],
            start_time=0.0,
            end_time=60.0
        )

        flights = [
            Flight.from_waypoint_list(
                drone_id="other",
                waypoints=[
                    Waypoint(50, 50, 50, timestamp=25.0),
                    Waypoint(50, 50, 50, timestamp=35.0)
                ]
            )
        ]

        # Run deconfliction
        service = DeconflictionService(safety_buffer=10.0)
        result = service.check_mission(mission, flights)

        # Package results
        results = [{
            "scenario_name": "Integration Test",
            "description": "Test scenario",
            "passed": True,
            "result": result.to_dict()
        }]

        with tempfile.TemporaryDirectory() as tmpdir:
            # Generate HTML report
            html_gen = HTMLReportGenerator()
            html_path = Path(tmpdir) / "report.html"
            html_gen.generate_report(results, str(html_path))
            assert html_path.exists()

            # Generate executive summary
            summary_gen = ExecutiveSummaryGenerator()
            summary_path = Path(tmpdir) / "summary.png"
            summary_gen.generate_dashboard(results, str(summary_path))
            assert summary_path.exists()
