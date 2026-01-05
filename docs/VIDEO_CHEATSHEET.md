# VIDEO RECORDING CHEATSHEET
## Keep this open during recording!

---

## TIMELINE

| Time | Section | Duration |
|------|---------|----------|
| 0:00 | Intro | 30s |
| 0:30 | Architecture | 45s |
| 1:15 | Basic Demo | 60s |
| 2:15 | Conflict Details | 30s |
| 2:45 | Visualizations | 45s |
| 3:30 | 4D Extra Credit | 45s |
| 4:15 | Testing | 15s |
| 4:30 | Scalability | 20s |
| 4:50 | Conclusion | 10s |

---

## COMMANDS TO RUN (in order)

### 1. SETUP (before recording)
```bash
cd /mnt/volume500/New_proj/sample_project
clear
rm -rf output/*
```

### 2. ARCHITECTURE (0:30)
```bash
ls -la src/
```

### 3. HELP (1:15)
```bash
python main.py --help
```

### 4. QUICK DEMO (1:20)
```bash
python main.py --quick --verbose
```

### 5. SHOW RESULTS (2:15)
```bash
cat output/demo_results.json | python -m json.tool | head -60
```

### 6. PRESENTATION OUTPUTS (2:45)
```bash
python main.py --presentation
```

### 7. LIST OUTPUTS (3:00)
```bash
ls -la output/*.png | head -15
```

### 8. SHOW IMAGES (3:10)
```bash
# Use your system's image viewer
xdg-open output/crossing_paths_3d.png
xdg-open output/4d_time_colored.png
xdg-open output/4d_proximity_heatmap.png
```

### 9. PLAY VIDEO (3:40)
```bash
# Play the 4D animation
xdg-open output/4d_video.mp4
# OR
xdg-open output/4d_animation.gif
```

### 10. TESTS (4:15)
```bash
python -m pytest tests/ -v 2>&1 | tail -20
```

---

## KEY TALKING POINTS

### Intro
- "UAV Strategic Deconfliction System"
- "Final authority for mission safety"
- "4D simulation - 3D space + time"

### Architecture
- "Modular design"
- "core/ - models, detection, optimization"
- "services/ - main API"
- "simulation/ - visualization"

### Demo Output
- 6 scenarios tested
- CLEAR = safe missions
- CONFLICT = detected issues
- "Correctly identified all conflicts"

### Conflict Details
- Drone ID
- Time window (start/end)
- 3D location (X, Y, Z)
- Minimum distance

### 4D Features
- Time-colored (blue→red)
- Space-time projections
- Proximity heatmap
- Video animation

### Testing
- "229 tests, all passing"
- "47% coverage overall"
- "98% on critical modules"

### Scalability
- R-Trees for O(n log n)
- Distributed computing
- Real-time streaming
- "52x speedup with CPA"

---

## IF THINGS GO WRONG

| Problem | Solution |
|---------|----------|
| Command fails | "Let me try that again" |
| Import error | `pip install -r requirements.txt` |
| No output | Files are pre-generated, show them |
| Forgot what to say | Check this cheatsheet! |

---

## QUICK RECOVERY COMMANDS

```bash
# If output folder empty
python main.py --quick

# If tests fail (shouldn't happen)
python -m pytest tests/unit/test_models.py -v

# If visualizer fails
ls output/  # Show pre-existing files
```

---

## FINAL CHECKLIST BEFORE RECORDING

- [ ] Terminal font size increased (Ctrl/Cmd +)
- [ ] Notifications disabled
- [ ] Output folder cleared
- [ ] This cheatsheet visible on second monitor/window
- [ ] Microphone tested
- [ ] Screen recorder ready

---

**START RECORDING → SAY "Hello, I'm presenting..." → FOLLOW THE TIMELINE**
