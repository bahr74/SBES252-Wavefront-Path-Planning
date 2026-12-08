# Optional bonus — experiment and demonstration

The bonus extends the original team viewer with editable start and goal cells, obstacles, a wave animation, robot playback, A* comparison and dynamic replanning. The required wavefront planner was not changed.

## Recorded experiment

Both algorithms used the same eight-neighbor moves with cost one. Each reported runtime is the median of five runs on the local machine, including validation but excluding plotting.

| Environment | Optimal moves | Wavefront expanded | A* expanded | Wavefront ms | A* ms |
|---|---:|---:|---:|---:|---:|
| Small | 19 | 180 | 88 | 0.297 | 0.576 |
| Big | 2233 | 43188 | 43092 | 65.058 | 243.622 |
| Random seed 10 | 15 | 1400 | 97 | 1.607 | 0.634 |
| Random seed 20 | 9 | 1425 | 10 | 1.681 | 0.195 |
| Random seed 30 | 23 | 1398 | 156 | 1.775 | 0.932 |

![Algorithm comparison](comparison.png)

A* gives fewer expansions on the open random maps, but the supplied large maze has long winding corridors. The Chebyshev heuristic does not account for walls, so A* expands nearly as many cells as wavefront and its heap overhead makes it slower in this run. These results do not establish a universal runtime ranking.

## Demo sequence

1. Run the small maze, reveal a few wave rings with Step, then Play.
2. Skip the wave and switch between Wavefront and A*. Both paths have 19 moves.
3. Generate a random map. Start moving, then click an orange path cell with Obstacle mode enabled. Observe the new path from the current robot cell.
4. Enclose the robot to produce a no-route state; remove an obstacle to allow it to continue.
5. Load the big maze and show the performance comparison.

## Tests

- Required planner: both supplied environments, 2,000 random grids, and input edge cases.
- Bonus A*: 502 comparisons against independent BFS, including both supplied mazes.
- Map import/export, reproducible map generation, malformed data rejection.
- Dynamic obstacle insertion, no-route detection and recovery for both algorithms.

The GUI is a simulated grid robot; this is not a physical robot, and the A* heuristic is search-based rather than machine-learning training.
