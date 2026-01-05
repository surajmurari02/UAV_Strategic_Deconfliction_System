# UAV Strategic Deconfliction System

A production-quality strategic deconfliction system for validating UAV waypoint missions in shared airspace. This system acts as the **final authority** for determining whether a drone's planned mission is safe to execute.

---

## 🚀 Evaluator Quick Start

**Run these commands in order to evaluate the system:**

### Option A: Local Python (Recommended)

```bash
# 1. Install dependencies
pip install -r requirements.txt

# 2. Verify installation (checks all imports and runs functional tests)
python verify_installation.py

# 3. Run test suite (229 tests)
pytest tests/ -v

# 4. Run demo scenarios (generates 2D/3D visualizations)
python main.py --quick

# 5. Generate all presentation outputs (HTML report, MP4 video, dashboards)
python main.py --presentation

# 6. View outputs
ls output/
```

### Option B: Docker (Zero Setup)

```bash
# 1. Build and test (runs 229 tests during build)
docker build -t uav-deconfliction .

# 2. Run demo and generate outputs
docker run -v $(pwd)/output:/app/output uav-deconfliction

# 3. Generate presentation outputs
docker run -v $(pwd)/output:/app/output uav-deconfliction python main.py --presentation

# 4. View outputs on host machine
ls output/
```

### Expected Results

| Command | Expected Output |
|---------|-----------------|
| `verify_installation.py` | "ALL CHECKS PASSED" with 20+ green checkmarks |
| `pytest tests/ -v` | "229 passed" in ~3 seconds |
| `main.py --quick` | "All scenarios passed successfully!" + 12 PNG files |
| `main.py` | Full demo with animations (GIF files) |
| `main.py --presentation` | HTML report + MP4 video + dashboard PNGs |

### Verify with Docker (Recommended - Zero Dependencies)

```bash
# Single command to build and verify (runs 229 tests during build)
docker build -t uav-deconfliction .

# If build succeeds, all tests passed! Now run demo:
docker run -v $(pwd)/output:/app/output uav-deconfliction

# Check outputs on your machine
ls output/
```

### Key Files to Review

| File | Description |
|------|-------------|
| `Reflection.md` | Design decisions, AI usage, scalability discussion |
| `docs/API.md` | Complete API documentation |
| `output/deconfliction_report.html` | Generated HTML report |
| `output/4d_video.mp4` | Generated 4D animation video |

### Deliverables Checklist (per Task.pdf)

| Requirement | Location | Status |
|-------------|----------|--------|
| **Code Repository** | This folder | ✅ |
| Modular Python solution | `src/` with 5 modules | ✅ |
| Well-documented code | Docstrings + type hints | ✅ |
| **Documentation** | | |
| README with setup instructions | `README.md` | ✅ |
| Reflection document (1-2 pages) | `Reflection.md` | ✅ |
| - Design decisions | Section 1-2 | ✅ |
| - Spatial/temporal checks explained | Section 2 | ✅ |
| - AI integration documented | Section 5 | ✅ |
| - Testing strategy | Section 4 | ✅ |
| - Scalability discussion | Section 6 | ✅ |
| **Functionality** | | |
| Spatial check | `src/core/spatial_check.py` | ✅ |
| Temporal check | `src/core/temporal_check.py` | ✅ |
| Conflict explanation | Returns drone ID, time, location | ✅ |
| Query interface | `DeconflictionService.check_mission()` | ✅ |
| **Visualization** | | |
| 2D/3D plots | `output/*_2d.png`, `*_3d.png` | ✅ |
| Conflict highlighting | Red markers on plots | ✅ |
| Multiple scenarios | 6 demo scenarios | ✅ |
| **Extra Credit** | | |
| 4D visualization (3D + time) | `output/4d_*.png`, `4d_video.mp4` | ✅ |
| **Testing** | | |
| Test suite | 229 tests in `tests/` | ✅ |
| Docker support | `Dockerfile`, `docker-compose.yml` | ✅ |

---

## Key Features

- **CPA Optimization**: Closest Point of Approach algorithm with up to 52x speedup
- **4D Visualization**: Time-colored trajectories, MP4 video, animated GIFs
- **Professional Reports**: HTML reports, executive dashboards, benchmark charts
- **Comprehensive Testing**: 229 tests with 47% code coverage
- **Path Generation**: Circular, helix, figure-8, grid survey patterns
- **Docker Support**: Fully containerized deployment

---

## Prerequisites

### System Requirements

| Requirement | Minimum | Recommended |
|-------------|---------|-------------|
| Python | 3.9+ | 3.11 |
| RAM | 2 GB | 4 GB |
| Disk Space | 500 MB | 1 GB |
| OS | Linux, macOS, Windows | Linux/macOS |

### Required Software

**Option A: Local Installation**
- Python 3.9 or higher
- pip (Python package manager)
- FFmpeg (optional, for MP4 video generation)

**Option B: Docker Installation**
- Docker 20.10+
- Docker Compose 2.0+ (optional)

---

## Installation

### Option 1: Local Installation (Recommended for Development)

```bash
# 1. Clone or download the repository
cd /path/to/sample_project

# 2. (Optional) Create a virtual environment
python3 -m venv venv
source venv/bin/activate  # Linux/macOS
# OR
venv\Scripts\activate     # Windows

# 3. Install dependencies
pip install -r requirements.txt

# 4. Verify installation (quick check)
python verify_installation.py

# 5. Run full test suite
python -m pytest tests/ -v --tb=short

# 6. Run the demo
python main.py --quick
```

**Verification Script Output:**
```
============================================================
  UAV Deconfliction System - Installation Verification
============================================================
  [OK] Python version 3.10+
  [OK] All core modules imported
  [OK] Conflict detection works
  [OK] Clear detection works
============================================================
  ALL CHECKS PASSED - System is ready to use!
============================================================
```

### Option 2: Docker Installation (Recommended for Deployment)

```bash
# 1. Navigate to project directory
cd /path/to/sample_project

# 2. Build the Docker image
docker build -t uav-deconfliction .

# 3. Run the demo (outputs saved to ./output/)
docker run -v $(pwd)/output:/app/output uav-deconfliction

# 4. Verify with tests
docker run uav-deconfliction python -m pytest tests/ -v
```

---

## Quick Start Guide

### Step 1: Run Your First Demo

```bash
# Quick demo - runs 6 scenarios, generates 2D/3D plots
python main.py --quick
```

**Expected Output:**
```
============================================================
 UAV Strategic Deconfliction System - Demo
============================================================
Running 6 demo scenarios...

Scenario: Clear Mission
  Status: CLEAR ✓

Scenario: Head-On Collision
  Status: CONFLICT
  Conflict with: other_headon
  Time: 19.1s - 20.9s
  Location: (100.0, 100.0, 50.0)

... (4 more scenarios)

All scenarios passed successfully!
```

### Step 2: Generate Full Outputs

```bash
# Generate all presentation materials
python main.py --presentation
```

This creates:
- 2D/3D trajectory plots (PNG)
- 4D time-colored visualizations (PNG)
- 4D animated video (MP4)
- HTML report with embedded images
- Executive summary dashboard (PNG)

### Step 3: View Results

```bash
# List generated outputs
ls -la output/

# Open HTML report (Linux)
xdg-open output/deconfliction_report.html

# Open HTML report (macOS)
open output/deconfliction_report.html
```

---

## Docker Usage (Detailed)

### Building the Image

```bash
# Standard build
docker build -t uav-deconfliction .

# Build with no cache (fresh build)
docker build --no-cache -t uav-deconfliction .
```

The build process:
1. Uses Python 3.11-slim base image
2. Installs system dependencies (matplotlib requirements)
3. Installs Python packages from requirements.txt
4. Runs all 229 tests to verify the build
5. Sets up the output directory

### Running Containers

```bash
# Quick demo (default)
docker run -v $(pwd)/output:/app/output uav-deconfliction

# Full presentation outputs
docker run -v $(pwd)/output:/app/output uav-deconfliction python main.py --presentation

# Run with verbose output
docker run -v $(pwd)/output:/app/output uav-deconfliction python main.py --quick --verbose

# Run benchmarks
docker run -v $(pwd)/output:/app/output uav-deconfliction python main.py --benchmark

# Run tests only
docker run uav-deconfliction python -m pytest tests/ -v

# Interactive shell
docker run -it -v $(pwd)/output:/app/output uav-deconfliction /bin/bash
```

### Using Docker Compose

```bash
# Run quick demo
docker-compose up uav-deconfliction

# Run full demo with animations
docker-compose --profile full up demo-full

# Run tests
docker-compose --profile test up tests

# Run all scenarios
docker-compose --profile all up all-scenarios

# Stop and remove containers
docker-compose down
```

### Docker Compose Services

| Service | Profile | Description |
|---------|---------|-------------|
| `uav-deconfliction` | default | Quick demo |
| `demo-full` | full | Full demo with animations |
| `tests` | test | Run test suite |
| `all-scenarios` | all | Run all scenarios |

---

## CLI Usage

```bash
# Basic demo (quick mode, no animations)
python main.py --quick

# Full demo with animations
python main.py

# Generate all presentation outputs
python main.py --presentation

# Run with optimizations enabled
python main.py --optimized --verbose

# Run benchmarks
python main.py --benchmark

# Show help
python main.py --help
```

### CLI Options

| Option | Description |
|--------|-------------|
| `--quick, -q` | Skip animations for faster execution |
| `--presentation, -P` | Generate HTML report, executive summary, MP4 video |
| `--optimized, -O` | Enable all optimizations |
| `--parallel, -p` | Enable multi-core processing |
| `--hierarchical, -H` | Enable coarse-to-fine checking |
| `--benchmark, -b` | Run performance benchmarks |
| `--verbose, -v` | Show detailed metrics |
| `--output, -o DIR` | Output directory (default: output/) |

---

## Architecture

```
sample_project/
├── src/
│   ├── core/
│   │   ├── models.py              # Data models (Waypoint, Mission, Flight)
│   │   ├── trajectory.py          # Trajectory interpolation
│   │   ├── conflict_detection.py  # Conflict detection engine
│   │   ├── predictive_pruner.py   # CPA optimization (O(1) pruning)
│   │   ├── spatial_check.py       # Spatial conflict checking
│   │   ├── temporal_check.py      # Temporal overlap detection
│   │   ├── advanced_algorithms.py # Hierarchical & incremental detection
│   │   ├── parallel_engine.py     # Multi-core processing
│   │   └── spatial_index.py       # KD-Tree spatial indexing
│   ├── services/
│   │   └── deconfliction_service.py  # Main API
│   ├── simulation/
│   │   ├── scenario_generator.py  # Test scenarios
│   │   ├── visualizer.py          # 2D/3D visualization
│   │   └── visualizer_4d.py       # 4D visualization & video
│   ├── reporting/
│   │   ├── html_report.py         # HTML report generator
│   │   └── executive_summary.py   # Dashboard generator
│   └── utils/
│       └── helpers.py             # Path generators, I/O utilities
├── tests/
│   ├── unit/                      # 229 unit tests
│   └── integration/               # Integration tests
├── docs/
│   ├── API.md                     # Complete API reference
│   ├── complexity_analysis.md     # Algorithm complexity analysis
│   ├── issues_faced.md            # Engineering challenges & solutions
│   ├── VIDEO_SCRIPT.md            # Demonstration video script
│   └── video_explanation.md       # 4D visualization guide
├── output/                        # Generated outputs (created on run)
├── main.py                        # CLI entry point
├── verify_installation.py         # Installation verification script
├── Dockerfile                     # Docker image definition
├── docker-compose.yml             # Docker Compose configuration
├── requirements.txt               # Python dependencies
├── Reflection.md                  # Design decisions & scalability
└── README.md                      # This file
```

---

## API Usage

### Basic Example

```python
from src.core.models import Mission, Flight, Waypoint
from src.services.deconfliction_service import DeconflictionService

# Create primary mission
mission = Mission.from_waypoint_list(
    drone_id="delivery_001",
    waypoints=[
        Waypoint(x=0.0, y=0.0, z=50.0),
        Waypoint(x=100.0, y=100.0, z=50.0),
    ],
    start_time=0.0,
    end_time=60.0
)

# Define other flights
others = [
    Flight.from_waypoint_list(
        drone_id="survey_002",
        waypoints=[
            Waypoint(x=50.0, y=0.0, z=50.0, timestamp=20.0),
            Waypoint(x=50.0, y=100.0, z=50.0, timestamp=40.0),
        ]
    )
]

# Check for conflicts
service = DeconflictionService(safety_buffer=10.0)
result = service.check_mission(mission, others)

if result.is_clear:
    print("Mission CLEAR")
else:
    for conflict in result.conflicts:
        print(f"CONFLICT with {conflict.conflicting_drone_id}")
        print(f"  Time: {conflict.conflict_time_start:.1f}s - {conflict.conflict_time_end:.1f}s")
        print(f"  Location: {conflict.conflict_location}")
```

### Using Path Generators

```python
from src.utils.helpers import (
    generate_circular_path,
    generate_helix_path,
    generate_figure_eight_path,
    generate_grid_survey_path,
    create_mission
)

# Circular patrol pattern
patrol_path = generate_circular_path(
    center=(500, 500, 100),
    radius=50,
    num_waypoints=12
)

# Spiral ascent
ascent_path = generate_helix_path(
    center=(0, 0, 0),
    radius=20,
    height=100,
    turns=3
)

# Survey grid (lawn-mower pattern)
survey_path = generate_grid_survey_path(
    corner=(0, 0, 75),
    width=200,
    length=100,
    num_passes=5
)
```

### Generating Reports

```python
from src.reporting.html_report import HTMLReportGenerator
from src.reporting.executive_summary import ExecutiveSummaryGenerator

# Generate HTML report
html_gen = HTMLReportGenerator()
html_gen.generate_report(results, "output/report.html")

# Generate executive dashboard
summary_gen = ExecutiveSummaryGenerator()
summary_gen.generate_dashboard(results, "output/dashboard.png")
```

---

## Output Types

| Output | Format | Description |
|--------|--------|-------------|
| 2D Plots | PNG | Top-down trajectory view |
| 3D Plots | PNG | 3D perspective with altitude |
| 4D Animation | GIF | Time-lapse animation |
| 4D Video | MP4 | High-quality video with rotating camera |
| 4D Time-Colored | PNG | Trajectories colored by time |
| 4D Space-Time | PNG | Space-time projection views |
| Proximity Heatmap | PNG | Danger zone visualization |
| HTML Report | HTML | Self-contained report with embedded images |
| Executive Summary | PNG | Dashboard for presentations |
| Benchmark Charts | PNG | Performance comparison graphs |
| Coverage Report | HTML | Interactive test coverage |

---

## Performance

### CPA Optimization Results

| Scenario | Standard | CPA Optimized | Speedup |
|----------|----------|---------------|---------|
| Clear Mission | 2.62ms | 0.05ms | **52x** |
| Altitude Separation | 1.77ms | 0.06ms | **29x** |
| Multiple Conflicts | 4.29ms | 1.96ms | **2.2x** |

### Complexity

| Operation | Time Complexity | Space Complexity |
|-----------|-----------------|------------------|
| Basic Detection | O(n × m × t) | O(n + m) |
| CPA Optimized | O(n × m) | O(n + m) |
| With Spatial Index | O(n × log m) | O(n + m) |

---

## Testing

```bash
# Run all tests
pytest tests/ -v

# Run with coverage report
pytest tests/ --cov=src --cov-report=html:output/coverage_report

# Run specific test file
pytest tests/unit/test_spatial_check.py -v

# Run only fast tests
pytest tests/unit/ -v --ignore=tests/integration/
```

### Test Statistics

- **Total Tests**: 229
- **Pass Rate**: 100%
- **Code Coverage**: 47%
- **Key Module Coverage**:
  - `predictive_pruner.py`: 98%
  - `models.py`: 98%
  - `spatial_check.py`: 95%
  - `temporal_check.py`: 89%

---

## Configuration

| Parameter | Default | Description |
|-----------|---------|-------------|
| `safety_buffer` | 10.0 | Minimum separation distance (meters) |
| `time_resolution` | 0.1 | Sampling interval (seconds) |
| `use_cpa_optimization` | True | Enable CPA-based pruning |

---

## Demo Scenarios

| Scenario | Description | Expected |
|----------|-------------|----------|
| Clear Mission | Well-separated flights | CLEAR |
| Head-On Collision | Direct collision course | CONFLICT |
| Crossing Paths | X-pattern intersection | CONFLICT |
| Altitude Separation | Same XY, different Z | CLEAR |
| Multiple Conflicts | Primary vs 3 drones | CONFLICT |
| Near Miss | Within safety buffer | CONFLICT |

---

## Troubleshooting

### Common Issues

| Issue | Solution |
|-------|----------|
| `ModuleNotFoundError` | Run `pip install -r requirements.txt` |
| `No module named 'src'` | Run from project root directory |
| MP4 not generated | Install FFmpeg: `apt install ffmpeg` or `brew install ffmpeg` |
| Docker volume empty | Use absolute path: `-v /full/path/output:/app/output` |
| Permission denied | Run `chmod +x main.py` or use `python main.py` |
| Matplotlib display error | Set `MPLBACKEND=Agg` for headless systems |

### Docker Troubleshooting

```bash
# Check if image exists
docker images | grep uav-deconfliction

# View build logs
docker build -t uav-deconfliction . 2>&1 | tee build.log

# Check container logs
docker logs <container_id>

# Clean up old containers/images
docker system prune -a
```

---

## Documentation

| Document | Description |
|----------|-------------|
| `README.md` | This file - setup and usage guide |
| `docs/API.md` | Complete API reference |
| `docs/complexity_analysis.md` | Algorithm complexity analysis |
| `docs/issues_faced.md` | Engineering challenges & solutions |
| `docs/VIDEO_SCRIPT.md` | Demonstration video recording guide |
| `docs/video_explanation.md` | 4D visualization guide |
| `Reflection.md` | Design decisions & scalability |

---

## License

MIT License

## Author

Suraj Murari
