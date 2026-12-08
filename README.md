# Wavefront Path Planning — SBES 252

New to the project? Read the [Project Guide](PROJECT_GUIDE.md) for setup, file structure, assignment and bonus details, verification status, limitations, and the team GitHub workflow.

## Required assignment
The original wavefront implementation uses eight equally weighted neighboring moves, in the order specified in the assignment. Coordinates are 1-based. The core algorithm is independent of the GUI and comparison code.

```powershell
python -m pip install -r requirements.txt
python main.py
python test_planner.py
```

The required small and large maze results are in `outputs/`, and the report is in `report/` (Word and PDF). The original `maze.mat` is unchanged. The explanation video is submitted separately.

## Optional bonus: Interactive Path Planning Lab

```powershell
python gui.py
```

- Open the supplied small maze or big maze, generate random rectangular obstacles, or load a custom text/CSV/MAT map.
- Select Start, Goal or Obstacle and click the grid to edit it.
- Use Step or Play to reveal the wavefront ring by ring, then move the robot. Skip wave / show path jumps to the path visualization.
- Choose Wavefront or A* (Chebyshev heuristic). Both minimize the number of unit-cost moves; tie-breaking can produce different equally short paths.
- Toggle an obstacle while the robot is moving. The current position remains fixed while a new route is calculated; if blocked, remove an obstacle to resume.
- Save the current raw map with its robot position and a PNG snapshot. Restart returns to the last loaded map/start state.

The team’s initial random-map viewer and map-file utilities were revised and extended. The assignment remains executable without the optional viewer. Tkinter is included with most standard Python installations; Pillow is used for efficient raster drawing.

## Custom maps and tests

```powershell
python bonus_cli.py --map examples/team_map.txt --start 2 2
python bonus_cli.py --random 32 32 --blocks 16 --seed 7
python gui.py --size 40 --blocks 25 --seed 7
python test_bonus.py
python benchmark.py
```

Text maps contain whitespace-separated integers (0: free, 1: obstacle, 2: goal). A saved map may include a comment of the form `# start 2 2`; legacy filled maps with a `# filled` header are restored to raw maps. Custom outputs and benchmark results are written to `bonus_outputs/`.

## Experimental comparison

See [bonus results](docs/bonus_results.md). A* uses an admissible and consistent Chebyshev distance because all eight moves cost one. Wavefront produces the entire goal-distance field; A* stops when it removes the goal from its priority queue. The expanded-cell counts therefore describe different workloads. Runtime is hardware-dependent (median of five runs); plotting is excluded.

## Structure

- `planner.py` — required wavefront algorithm
- `main.py`, `visualization.py` — required examples and output files
- `maps.py`, `gui.py`, `bonus_cli.py` — optional map editing, animation, and custom runs
- `bonus_algorithms.py`, `benchmark.py` — A*, replanning, comparison
- `test_planner.py`, `test_bonus.py` — independent reference tests
- `maze.mat`, `examples/` — input maps
