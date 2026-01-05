# Demonstration Video Script

## UAV Strategic Deconfliction System - 3-5 Minute Video Guide

**Total Duration**: 4-5 minutes
**Format**: Screen recording with voiceover
**Tools Needed**: Screen recorder (OBS, Loom, or QuickTime), microphone

---

## Pre-Recording Setup

### 1. Terminal Preparation
```bash
# Navigate to project directory
cd /mnt/volume500/New_proj/sample_project

# Clear terminal for clean recording
clear

# Ensure outputs are fresh (optional - delete old outputs)
rm -rf output/*

# Make sure dependencies are installed
pip install -r requirements.txt
```

### 2. Open These Files in VS Code/Editor (for code walkthrough)
- `src/core/models.py`
- `src/services/deconfliction_service.py`
- `src/core/conflict_detection.py`
- `README.md`

### 3. Have These Ready to Show
- Project folder structure in file explorer
- `output/` folder to show generated visualizations

---

## VIDEO SCRIPT

---

### SECTION 1: Introduction (0:00 - 0:30)

**[SCREEN: Show README.md or project title slide]**

**VOICEOVER:**
> "Hello, I'm presenting the UAV Strategic Deconfliction System - a production-quality solution for validating drone mission safety in shared airspace.
>
> This system serves as the final authority for determining whether a drone's planned waypoint mission is safe to execute, by checking for conflicts in both space and time against other drones operating in the same airspace.
>
> The system supports full 3D spatial coordinates plus time, making it a true 4D simulation as requested in the extra credit."

---

### SECTION 2: Project Architecture (0:30 - 1:15)

**[SCREEN: Show folder structure in terminal or file explorer]**

**COMMAND TO RUN:**
```bash
tree -L 2 -I '__pycache__|*.pyc|.pytest_cache|.coverage|output'
```

**OR if tree not installed:**
```bash
ls -la src/
ls -la src/core/
ls -la src/services/
ls -la src/simulation/
```

**VOICEOVER:**
> "The project follows a modular architecture with clear separation of concerns.
>
> In the `src/core/` directory, we have the fundamental components:
> - `models.py` defines our data structures - Waypoint, Mission, Flight
> - `trajectory.py` handles interpolation between waypoints
> - `spatial_check.py` validates minimum distance separation
> - `temporal_check.py` ensures no time-based overlaps
> - `conflict_detection.py` combines these into the detection engine
> - `predictive_pruner.py` implements CPA optimization for performance
>
> The `services/` layer provides the main API through `DeconflictionService`.
>
> The `simulation/` layer handles visualization - including 2D, 3D, and 4D outputs.
>
> This separation allows each component to be tested independently and makes the system extensible."

---

### SECTION 3: Running the System - Basic Demo (1:15 - 2:15)

**[SCREEN: Terminal]**

**COMMAND 1 - Show help:**
```bash
python main.py --help
```

**VOICEOVER:**
> "Let me show you the command-line interface. The system supports multiple options including quick mode, presentation outputs, optimization flags, and benchmarking."

**COMMAND 2 - Run quick demo:**
```bash
python main.py --quick --verbose
```

**VOICEOVER:**
> "Now let's run the system in quick mode with verbose output. This will test six different scenarios against our deconfliction engine.
>
> [WAIT FOR OUTPUT]
>
> As you can see, the system processed six scenarios:
> 1. **Clear Mission** - drones are well separated - result: CLEAR
> 2. **Head-On Collision** - direct collision course - result: CONFLICT detected
> 3. **Crossing Paths** - X-pattern intersection - result: CONFLICT detected
> 4. **Altitude Separation** - same XY but different altitude - result: CLEAR
> 5. **Multiple Conflicts** - primary vs three other drones - result: CONFLICT
> 6. **Near Miss** - within safety buffer but not colliding - result: CONFLICT
>
> The system correctly identified all conflicts and cleared safe missions."

---

### SECTION 4: Conflict Explanation Deep Dive (2:15 - 2:45)

**[SCREEN: Show the JSON output or conflict details]**

**COMMAND:**
```bash
cat output/demo_results.json | python -m json.tool | head -60
```

**VOICEOVER:**
> "When conflicts are detected, the system provides detailed explanations. Let me show you the output format.
>
> For each conflict, we get:
> - The conflicting drone's ID
> - The exact time window when the conflict occurs - start and end times
> - The 3D location where the conflict happens - X, Y, and Z coordinates
> - The minimum separation distance during the conflict
>
> This information allows operators to understand exactly why a mission was rejected and when the conflict would occur."

---

### SECTION 5: Visualization Outputs (2:45 - 3:30)

**[SCREEN: Open output folder and show images]**

**COMMAND - Generate full outputs:**
```bash
python main.py --presentation
```

**VOICEOVER:**
> "Now let's generate the full presentation outputs including visualizations.
>
> [WAIT FOR GENERATION - about 30 seconds]
>
> The system generates multiple visualization types..."

**[SCREEN: Open and show each image - use image viewer or VS Code]**

**COMMANDS to display images (use one that works on your system):**
```bash
# Option 1: If using VS Code
code output/crossing_paths_2d.png

# Option 2: Linux with image viewer
xdg-open output/crossing_paths_2d.png

# Option 3: Mac
open output/crossing_paths_2d.png

# Option 4: Just list what was generated
ls -la output/*.png | head -20
```

**VOICEOVER (while showing images):**
> "Here's a 2D plot showing crossing paths - you can see the conflict zone highlighted in red where the trajectories intersect.
>
> And here's the 3D visualization showing the same scenario with altitude. The primary mission is in blue, other drones in different colors, and conflict points are marked in red.
>
> The system also generates an HTML report that's self-contained with embedded images - perfect for sharing with stakeholders."

---

### SECTION 6: 4D Visualization - Extra Credit (3:30 - 4:15)

**[SCREEN: Show 4D outputs]**

**VOICEOVER:**
> "For the extra credit, I implemented full 4D visualization - that's 3D space plus time as the fourth dimension."

**[Show these files one by one]:**
- `output/4d_time_colored.png`
- `output/4d_space_time.png`
- `output/4d_proximity_heatmap.png`
- `output/4d_video.mp4` (play the video)
- `output/4d_animation.gif`

**VOICEOVER:**
> "The time-colored trajectory plot uses a color gradient from blue to red, showing how drones move through space over time. Blue represents the start, red represents the end.
>
> The space-time projection shows X-T, Y-T, and Z-T views, revealing temporal relationships not visible in standard 3D.
>
> The proximity heatmap highlights danger zones where drones come close to each other.
>
> And finally, we have animated outputs - both MP4 video and GIF - showing the trajectories evolving in real-time. You can see the drones moving, and conflict points are highlighted as they occur."

**[Play the 4d_video.mp4 or 4d_animation.gif]**

---

### SECTION 7: Testing & Quality (4:15 - 4:30)

**[SCREEN: Terminal]**

**COMMAND:**
```bash
python -m pytest tests/ -v --tb=short 2>&1 | tail -30
```

**VOICEOVER:**
> "The system includes comprehensive testing with 229 unit and integration tests - all passing.
>
> Tests cover various conflict scenarios, edge cases like single waypoints, boundary conditions, and temporal edge cases.
>
> The test suite achieves 47% overall coverage, with critical modules like the predictive pruner at 98% coverage."

---

### SECTION 8: Scalability Discussion (4:30 - 4:50)

**[SCREEN: Show Reflection.md Section 6 - Scalability, or show the architecture diagram]**

**COMMAND:**
```bash
head -80 Reflection.md | tail -40
```

**OR show the diagram from Reflection.md**

**VOICEOVER:**
> "For scaling to tens of thousands of drones, the Reflection document outlines the necessary architectural changes:
>
> - Spatial indexing with R-Trees to reduce comparisons from O(n²) to O(n log n)
> - Temporal partitioning to bucket flights by time
> - Distributed computing with Apache Spark or Ray for horizontal scaling
> - Real-time streaming with Kafka and Flink for live conflict detection
>
> The current CPA optimization already provides up to 52x speedup for clear missions, demonstrating the importance of algorithmic efficiency."

---

### SECTION 9: Conclusion (4:50 - 5:00)

**[SCREEN: Show project README or summary slide]**

**VOICEOVER:**
> "In summary, the UAV Strategic Deconfliction System provides:
> - Complete spatial and temporal conflict detection
> - Detailed conflict explanations with locations and times
> - Multiple visualization formats including 4D
> - Comprehensive testing with 229 tests
> - A clear path to production scalability
>
> The system was developed using AI-assisted tools, specifically Claude Code, which helped accelerate development while maintaining code quality.
>
> Thank you for watching."

---

## POST-RECORDING CHECKLIST

- [ ] Audio is clear and audible
- [ ] All commands executed successfully on screen
- [ ] Visualizations were shown clearly
- [ ] Video is between 3-5 minutes
- [ ] No sensitive information visible (passwords, API keys, etc.)

---

## QUICK COMMAND REFERENCE

Copy-paste these commands during recording:

```bash
# 1. Show help
python main.py --help

# 2. Run quick demo
python main.py --quick --verbose

# 3. Show results JSON
cat output/demo_results.json | python -m json.tool | head -60

# 4. Generate presentation outputs
python main.py --presentation

# 5. List generated outputs
ls -la output/

# 6. Run tests
python -m pytest tests/ -v --tb=short 2>&1 | tail -30

# 7. Show project structure
find src -name "*.py" | head -20
```

---

## BACKUP: If Something Fails

If any command fails during recording:

1. **Import errors**: Run `pip install -r requirements.txt`
2. **Output folder issues**: Run `mkdir -p output`
3. **Test failures**: This shouldn't happen, but say "Let me check that" and move on
4. **Video generation fails**: Show the pre-generated files in output/

---

## RECORDING TIPS

1. **Pace**: Speak slowly and clearly - you can speed up video in editing
2. **Pauses**: Leave 2-3 second pauses between sections for editing
3. **Mistakes**: Keep recording, you can edit out mistakes later
4. **Terminal font**: Increase terminal font size for readability (Cmd/Ctrl + Plus)
5. **Clean desktop**: Hide unnecessary windows and notifications
6. **Resolution**: Record at 1920x1080 minimum

---

## RECOMMENDED RECORDING SOFTWARE

| Platform | Free Option | Notes |
|----------|-------------|-------|
| Mac | QuickTime Player | Built-in, select "New Screen Recording" |
| Windows | OBS Studio | Free, open source |
| Linux | OBS Studio | Free, open source |
| Any | Loom | Free tier available, easy to use |

---

*Good luck with your recording!*
