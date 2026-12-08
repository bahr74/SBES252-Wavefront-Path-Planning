# Project Guide — SBES 252 Wavefront Path Planning

This guide is for a teammate taking over the actual repository. It describes the files inspected on **8 December 2026**, the implemented behavior, recorded results, and verification limits. It does not include student identities, contact details, or credentials.

## 1. Start here

The project plans a shortest path through a grid using eight equally weighted neighboring moves. It contains three related layers:

| Layer | What is implemented | Main files |
|---|---|---|
| Core assignment | Goal-centered wavefront propagation, trajectory extraction, two supplied examples, numeric exports and plots | `planner.py`, `main.py`, `visualization.py` |
| Team bonus | Random maps, file import/export, a graphical grid viewer and custom runs | `maps.py`, `gui.py`, `bonus_cli.py` |
| Advanced bonus | Editable start/goal/obstacles, wave reveal, robot playback, A* comparison, obstacle-triggered replanning and benchmarks | `gui.py`, `bonus_algorithms.py`, `benchmark.py` |

“Team bonus” and “advanced bonus” are onboarding labels for the implemented features. The current repository combines them in one viewer; it does not contain separate bonus versions or an instructor-approved bonus rubric. The README describes the initial team random-map viewer as revised and extended. The original assignment handout is not tracked here, so requirements are reconstructed from the code, README, tests and existing report rather than independently rechecked against that handout.

Recommended reading order: this guide → `README.md` → `planner.py` → `main.py` → `test_planner.py` → `maps.py` → `bonus_algorithms.py` → `gui.py` → [bonus results](docs/bonus_results.md).

## 2. Actual file structure

```text
SBES252-Wavefront-Path-Planning/
├── README.md                     Quick introduction and commands
├── PROJECT_GUIDE.md              Team onboarding and current status
├── requirements.txt              scipy, matplotlib, Pillow (unversioned)
├── .gitignore                    Ignores caches, virtual environments and bonus outputs
├── .gitattributes                Text line endings and binary file handling
├── planner.py                    Required planner and wavefront/path helpers
├── main.py                       Small map, expected small path and both assignment runs
├── visualization.py              File-based Matplotlib trajectory/value-map plots
├── maps.py                       Map validation, loading, saving and seeded generation
├── gui.py                        Tkinter/Pillow interactive planning lab
├── bonus_cli.py                  Custom/random-map command-line runs
├── bonus_algorithms.py           Result, Wavefront wrapper, A*, Robot replanning model
├── benchmark.py                  Five-case comparison; median of five runs per algorithm
├── test_planner.py               Independent BFS reference and core checks
├── test_bonus.py                 A*, map utility and dynamic replanning checks
├── maze.mat                      Large input maze; MATLAB variable named map
├── examples/
│   └── team_map.txt               Small MATLAB-style text map; no saved start header
├── outputs/                      Tracked core assignment evidence
│   ├── small_value_map.txt
│   ├── small_trajectory.txt
│   ├── small_value_map.png
│   ├── small_maze.png
│   ├── big_value_map.txt
│   ├── big_trajectory.txt
│   ├── big_maze.png
│   ├── run_log.txt
│   └── test_log.txt
├── docs/                         Tracked bonus experiment snapshot
│   ├── bonus_results.md
│   ├── comparison.csv
│   └── comparison.png
├── report/
│   ├── Project_Report.docx        Existing assignment report
│   └── Project_Report.pdf         Existing PDF report
└── bonus_outputs/                Local generated results; ignored by Git
```

An ignored `.venv/` was also created during this documentation audit. It is a local environment, not a deliverable; dependency installation did not succeed in this session. Caches may appear after Python runs. There is no tracked CI workflow, lockfile, packaging configuration, explanation video, or original assignment PDF. The report is an existing core-assignment artifact; do not assume it documents the newer bonus features. Review existing report content and metadata before sharing it publicly.

## 3. Core assignment: representation and algorithm

### Public interface

```python
from planner import planner

value_map, trajectory = planner(env_map, start_row, start_column)
```

- Input is a nonempty rectangular grid: `0` free, `1` obstacle, `2` goal.
- Public coordinates are **1-based `(row, column)`**, not `(x, y)`. Row increases downward; column increases rightward. Internal helper indexes are 0-based.
- The input map is copied. `value_map` and `trajectory` are Python lists; trajectory entries are coordinate tuples including both start and goal.
- Move priority for ties: **Up, Right, Down, Left, Upper Right, Lower Right, Lower Left, Upper Left**.
- Orthogonal and diagonal moves both cost **one**. The implementation allows a diagonal even if an adjacent orthogonal cell is blocked; it does not enforce corner clearance.

### How it works

1. Locate the goal, whose value remains `2`.
2. Expand a breadth-first wave from the goal. Previously unreached free neighbors receive `3`, then `4`, and so on.
3. From the start, repeatedly choose the smallest reachable neighboring value. Strict comparison preserves the stated move priority on ties.
4. Return the filled map and the path to the goal.

A reachable cell at minimum distance `d` has value `d + 2`. Therefore, a valid start with value `v` requires `v - 2` moves; the trajectory has one more cell than moves. Wavefront time and storage are O(rows × columns), with eight fixed neighbors per cell.

Obstacles stay `1`; unreachable free cells stay `0`. An out-of-bounds, blocked or unreachable start returns an empty trajectory after propagation. A missing goal prints a message and returns a copied map with an empty path. Malformed shape, unsupported cell values, multiple goals and fractional start coordinates raise `ValueError` in the applicable validation paths. Start-at-goal returns a one-cell trajectory. The bonus map validator is stricter than the core interface: it requires **exactly one** goal.

### Supplied examples and saved results

| Case | Input | Size | Start | Goal | Start value | Path cells | Moves |
|---|---|---|---|---|---:|---:|---:|
| Small | `SMALL_MAP` in `main.py` | 14 × 20 | `(13, 2)` | `(3, 18)` | 21 | 20 | 19 |
| Big | `maze.mat`, variable `map` | 242 × 242 | `(45, 4)` | `(5, 150)` | 2235 | 2234 | 2233 |

These values are supported by `outputs/run_log.txt`, the numeric exports, and assertions in the code/tests. `main.py` checks the small trajectory against `PDF_TRAJECTORY`, an embedded expected example; the original PDF is not present for an independent source comparison.

`python main.py` writes the seven numeric/PNG outputs shown under `outputs/`. It does **not** update `run_log.txt` or `test_log.txt` automatically. `visualization.py` uses the Agg backend and saves plots without opening a window. There is no generated big value-map PNG.

## 4. Setup and exact run commands

Run commands from the repository root. The examples below use Windows PowerShell. The advanced code uses Python union type syntax, so use **Python 3.10 or newer**; the interpreter available during this audit was Python 3.12.10. Compatibility across all newer versions has not been tested.

For a new checkout:

```powershell
git clone https://github.com/bahr74/SBES252-Wavefront-Path-Planning.git
Set-Location .\SBES252-Wavefront-Path-Planning
```

For an existing checkout, open PowerShell in its root instead of cloning again. Then create and use an isolated environment:

```powershell
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
.\.venv\Scripts\python.exe --version
```

Using the environment's Python directly avoids PowerShell activation-policy problems. All commands below use that interpreter. On macOS/Linux, substitute `.venv/bin/python`.

| Dependency | Used for |
|---|---|
| SciPy | Reading the MATLAB large maze |
| Matplotlib | Core PNG exports and benchmark chart |
| Pillow | Efficient GUI raster drawing and PNG snapshots |
| Tkinter | Desktop window and controls; supplied with many Python installations, not installed by `requirements.txt` |
| NumPy | Transitive dependency of the scientific/plotting packages; not directly listed |

No dependency versions are pinned. The pure core `planner.py` uses no third-party libraries, but `main.py`, both test scripts and the bonus entry points import components that require the installed packages. Install the full requirements for the documented workflow.

### Core run and tests

```powershell
.\.venv\Scripts\python.exe main.py
.\.venv\Scripts\python.exe test_planner.py
.\.venv\Scripts\python.exe test_bonus.py
```

Run tests without Python's `-O` option: these scripts use `assert`. They are executable test scripts, not a configured pytest suite. A successful test run prints PASS summaries; an assertion failure or import error needs investigation. The core test compares computed paths/maps to the tracked numeric exports, so those files must be present.

To deliberately refresh the saved logs as well as the generated core artifacts:

```powershell
.\.venv\Scripts\python.exe main.py | Tee-Object -FilePath outputs/run_log.txt
.\.venv\Scripts\python.exe test_planner.py | Tee-Object -FilePath outputs/test_log.txt
```

These commands replace tracked evidence. Review resulting diffs before committing.

### Interactive bonus

```powershell
.\.venv\Scripts\python.exe gui.py
.\.venv\Scripts\python.exe gui.py --size 40 --blocks 25 --seed 7
.\.venv\Scripts\python.exe gui.py --map examples/team_map.txt --start 2 2
.\.venv\Scripts\python.exe gui.py --map maze.mat --start 45 4
```

The default GUI opens a random 32 × 32 map with 16 block-placement attempts. `--size` creates a square map. A supplied seed controls the initial random map; later presses of Generate random map choose fresh seeds, shown in the status line.

### Custom and reproducible command-line runs

```powershell
.\.venv\Scripts\python.exe bonus_cli.py --map examples/team_map.txt --start 2 2
.\.venv\Scripts\python.exe bonus_cli.py --map maze.mat --start 45 4 --algorithm both --out bonus_outputs/big
.\.venv\Scripts\python.exe bonus_cli.py --random 32 32 --blocks 16 --seed 7
.\.venv\Scripts\python.exe bonus_cli.py --random 20 30 --obstacles 0.25 --seed 7 --algorithm astar --out bonus_outputs/astar_demo
.\.venv\Scripts\python.exe bonus_cli.py --help
.\.venv\Scripts\python.exe gui.py --help
```

`--map` and `--random ROWS COLS` are mutually exclusive. The default algorithm is `both`, default output directory is `bonus_outputs/custom`, and CLI default seed is `1`. With `--blocks`, generation uses rectangular obstacles; otherwise it uses independent per-cell obstacle probability (`--obstacles`, default `0.25`). Block placements can overlap. Neither generator guarantees connectivity. `--start ROW COL` overrides saved/generated start, and `--goal ROW COL` relocates the goal to a traversable cell on an otherwise valid map.

The CLI writes `map.txt`, selected `wavefront_trajectory.txt`/`astar_trajectory.txt`, and `value_map.txt` when Wavefront runs. It prints moves, expanded cells and milliseconds; it does not create a trajectory PNG. No route is represented by an empty trajectory and `moves=None`, rather than necessarily a command error. Reuse of an output directory overwrites relevant files and can leave older, unrelated result files; use distinct `--out` directories for separate experiments.

## 5. Team bonus: maps and viewer

### Map files

- TXT/CSV input accepts integer rows separated by whitespace or commas. MATLAB-style `map=[ ...; ... ];` wrappers are supported, as demonstrated in `examples/team_map.txt`.
- All rows must have equal width, contain only `0/1/2`, and include exactly one goal.
- An optional line `# start 2 2` stores a 1-based start. The example map has no such header, so specify `--start 2 2` when launching it from the CLI.
- A `# filled` header tells the loader to restore values above `2` to raw free cells. Without that header a wavefront value map is not a valid raw input map.
- MAT input expects a variable named `map` and does not provide a saved start through `load_start()`.
- GUI Load map chooses the first free cell, or the goal if none is free, when no start header exists. GUI command-line launch and `bonus_cli.py` require an explicit or saved start for a file map.

### GUI operation

1. Choose Small assignment map, Big assignment maze, Generate random map, or Load map.
2. Select the click action: Obstacle toggles a wall; Start relocates the robot; Goal relocates the goal. Current robot/goal cells cannot be toggled into walls. Start and Goal placement require a traversable cell.
3. Select Wavefront or A*. Step reveals one wave layer or advances one robot move. Play automates this sequence; Pause stops it. Skip wave / show path stops playback and reveals the route; press Play again to move.
4. Use the speed slider to adjust playback. Restart restores the last loaded map/start state; setting Start or Goal loads a new state and therefore establishes a new restart baseline.
5. Save map + snapshot writes a raw text map with the robot's current position as its saved start, plus a PNG grid snapshot beside it. It does not save the whole application window or a video.

Colors: dark blue walls, green goal, cyan robot, orange remaining route, red travel history and pale blue wave. At the goal, the goal color takes precedence over the robot color. Grid lines and wave numbers appear only when cells are large enough on screen.

## 6. Advanced bonus: A*, animation and replanning

### Search comparison

`bonus_algorithms.py` wraps the unchanged core planner and implements A* with a heap frontier. Its heuristic is Chebyshev distance, `max(abs(delta_row), abs(delta_column))`, appropriate for unit-cost eight-direction movement. Both algorithms minimize moves under the same corner-permitting grid model. Equal optimal lengths can have different trajectories because of tie-breaking. A* is a search algorithm, not a learned or trained model.

The `Result` object stores the path, expansion count, elapsed milliseconds, optional wavefront values, and a derived move count. A* returns no full value map. Wavefront “expanded” counts all goal-reachable cells, including the goal; A* counts closed cells, including the goal when found. Wavefront computes the whole distance field, while A* stops when it pops the goal. These counts compare different workloads.

The wave animation reveals an **already computed** field layer by layer; it does not pause the planner's actual search. A* displays a path, not a frontier-expansion animation.

### Dynamic obstacle changes

`Robot` owns a copied raw map, current position, travel history, selected algorithm, result and obstacle-change replan count. After a successful obstacle toggle it recomputes the full route from the current robot cell. It keeps the current position and history. This is full replanning, not incremental D* or a physical robot controller.

To demonstrate: load the small map → reveal a few wave layers → show the path → Play → toggle a future route cell in Obstacle mode. The robot follows the recomputed route. Block every exit to demonstrate no route, then remove a wall and press Play if playback has stopped. Both algorithms support blocked-route recovery. The displayed Replans counter tracks successful obstacle toggles; it is not a count of every algorithm invocation.

### Benchmark

```powershell
.\.venv\Scripts\python.exe benchmark.py
```

This runs small, big, and three 40 × 40 block maps with 30 placement attempts and seeds `10`, `20`, `30`. Each algorithm runs five times per map. It asserts repeat-length consistency and equal move counts, then writes `bonus_outputs/comparison.csv` and `bonus_outputs/comparison.png`. It does not automatically update `docs/`.

The tracked experiment snapshot in [docs/comparison.csv](docs/comparison.csv) records:

| Map | Moves (both) | Wavefront expanded | A* expanded | Wavefront median ms | A* median ms |
|---|---:|---:|---:|---:|---:|
| Small | 19 | 180 | 88 | 0.297 | 0.576 |
| Big | 2233 | 43188 | 43092 | 65.058 | 243.622 |
| Random seed 10 | 15 | 1400 | 97 | 1.607 | 0.634 |
| Random seed 20 | 9 | 1425 | 10 | 1.681 | 0.195 |
| Random seed 30 | 23 | 1398 | 156 | 1.775 | 0.932 |

These are saved measurements, not new timings from this documentation audit. Timing includes validation and planning (including core path extraction), but excludes plotting. Hardware, Python/library versions and system load affect results; the saved snapshot has no complete environment manifest. A* expanded fewer cells in these cases but was slower on both supplied mazes. Do not claim a universal runtime advantage. If replacing the published snapshot, review and copy both generated files into `docs/` and update `docs/bonus_results.md` together.

## 7. Tests and verification evidence

### What the repository test scripts cover

| Script/evidence | Supported coverage |
|---|---|
| `test_planner.py` | Both supplied maps against independent deque-based BFS; exact value maps and tie-broken trajectories; tracked numeric exports; input nonmutation; 2,000 seeded random grids; malformed maps, invalid/blocked/unreachable starts, no goal, and start-at-goal |
| `outputs/test_log.txt` | Recorded supplied-maze checks PASS, 2,000/2,000 random checks PASS (1,083 empty paths), edge cases PASS |
| `test_bonus.py` | 502 A*-versus-BFS cases: both supplied maps plus 500 seeded random grids; route validity; seeded block-map reproducibility; raw and filled text roundtrips; malformed text rejection; example-map load; obstacle insertion and blocked-route recovery for both algorithms |
| `docs/bonus_results.md` | Written bonus test/experiment summary; not a separate raw full-suite execution log |

### Checks performed for this guide on 8 December 2026

- Parsed all 10 root Python files successfully with Python 3.12.10, without changing source files.
- Reused the existing BFS reference/check functions and small-map constants through standard-library AST extraction, avoiding imports that require missing scientific libraries. The small fixture, its numeric exports and 2,000 seeded random core comparisons passed; 1,083 cases returned empty paths.
- Supplementary A* verification passed 501 cases (small plus 500 seeded random maps), with shortest-length and route-validity checks. **This excludes the big MAT maze and is not the full 502-case script.**
- Supplementary seeded block-map save/load and example-map load passed. A blocked route recovered after obstacle removal for both algorithms.
- Both normal test-script launches stopped at `ModuleNotFoundError: No module named 'scipy'`. The default interpreter also lacked Matplotlib and Pillow. A local `.venv` was created, but pip could not resolve SciPy from its available package source; requirements installation failed.
- The full test scripts, big-maze computation, benchmark and live GUI were **not successfully rerun** in this audit. Historical results above remain recorded evidence, not a claim of a fresh full pass or visual acceptance.

## 8. Current status and limitations

At the start of the audit, `git status --short --branch` showed a clean `main` tracking `origin/main`. Both local refs pointed to `8b11f98`. Local history contains:

| Commit | Subject |
|---|---|
| `cefbd57` | Add verified wavefront assignment baseline |
| `8b11f98` | Add interactive planner, A-star comparison and obstacle replanning |

The configured fetch/push remote is [bahr74/SBES252-Wavefront-Path-Planning](https://github.com/bahr74/SBES252-Wavefront-Path-Planning). No network fetch was performed during this audit: matching local refs does not prove that the live GitHub branch has no newer commits. Repository visibility, collaborator access and branch-protection settings were not checked.

This handoff adds this guide and a README link. It changes no Python source, existing report, input maze, or saved result. No commit or push was performed.

Keep these limits in mind:

- This is a discrete point-robot simulation. No robot size, clearance, continuous dynamics, sensors or hardware integration is modeled.
- Diagonal corner passage is allowed; changing that rule changes both correctness expectations and the saved paths.
- Unit diagonal cost differs from Euclidean-distance planning. There are no weighted terrain costs or four-direction mode.
- Random start and goal are free cells but may be disconnected. A no-route result can be legitimate.
- Map and numeric-coordinate validation is useful but is not a general-purpose hostile-input parser. Use the documented integer coordinate format.
- Full search/replanning and GUI comparisons run synchronously; large maps and long wave animations can be slow. This is not a real-time performance guarantee.
- No automated GUI interaction suite, CI execution, dependency lockfile or cross-platform verification is tracked.
- The explanation video is described in README as submitted separately; no video or evidence of its delivery is present here. Submission completion, grading, and bonus acceptance are unverified.

## 9. GitHub collaboration workflow

Use branches and pull requests so teammates can review code, results and documentation together. The following is a recommended workflow, not a claim that repository protections already enforce it. Do not put student IDs, private contact information, credentials or personal local paths into commits, PR text, screenshots or new public documentation.

### Begin a contribution

First inspect local work. If there are changes, preserve and review them before updating branches; do not discard a teammate's work.

```powershell
git status --short --branch
git remote -v
git fetch origin
git switch main
git pull --ff-only origin main
git switch -c docs/team-onboarding
```

Choose a distinct branch name for each task, such as `feature/map-editor` or `fix/map-validation`. Fetch/pull require network access and may require account authorization. If `--ff-only` fails, inspect the divergence with the team before choosing a merge or rebase; do not force-reset.

### Review and validate

```powershell
git diff --check
git diff --stat
git diff
.\.venv\Scripts\python.exe test_planner.py
.\.venv\Scripts\python.exe test_bonus.py
```

For algorithm/output changes, also run `main.py`; for comparison changes, run `benchmark.py`. Manually exercise affected GUI interactions. Inspect regenerated figures and numeric paths, and explain any output changes. Do not replace a successful test claim with a blocked run: report the missing dependency or actual failure.

For this documentation handoff, `PROJECT_GUIDE.md` is initially untracked and therefore absent from ordinary `git diff` until staged; open it directly for review. Existing code and outputs should have no changes.

### Commit, then publish only after review

For this guide, stage only the intended documents when ready:

```powershell
git add README.md PROJECT_GUIDE.md
git diff --cached --check
git diff --cached
git commit -m "Document project setup, bonuses and team workflow"
```

After the user/team has reviewed and authorized publication, push the reviewed branch:

```powershell
git push -u origin docs/team-onboarding
```

On GitHub, open a pull request from that branch to `main`. Describe what changed, why, checks actually performed, and remaining limits. Have a teammate review it and use the agreed merge method. Avoid force-pushing or pushing directly to shared `main` without team agreement. Never stage the whole working directory blindly; `.gitignore` excludes generated bonus files and environments, but does not replace a privacy/content review.

After the pull request is merged, update local `main` with `git pull --ff-only origin main`. Keep this guide and the README synchronized when entry points, map formats, movement rules or result evidence change.

## 10. Next teammate actions

1. Review this guide and the README link, particularly the feature descriptions and verification limits.
2. Complete requirements installation in a working Python environment, then rerun both normal test scripts and `main.py`.
3. Launch the GUI and manually demonstrate small-map playback, A* switching, obstacle replanning, no-route recovery and map/snapshot save/reload.
4. Rerun the benchmark if presenting current timing claims. Keep measured results separate from the historical snapshot until reviewed.
5. Confirm the original assignment/submission requirements and separate video status with the team. Review the existing reports for private details before any broader sharing.
6. After review, follow the branch/PR workflow above. This documentation audit has not published any changes.
