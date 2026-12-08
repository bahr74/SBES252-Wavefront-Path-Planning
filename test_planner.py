"""Optional reference tests; no reference search is used by planner.py."""
from collections import deque
from contextlib import redirect_stdout
from io import StringIO
from pathlib import Path
import random

from scipy.io import loadmat
from main import SMALL_MAP, PDF_TRAJECTORY
from planner import planner


def reference(grid, start):
    rows, cols = len(grid), len(grid[0])
    goal = next((r, c) for r in range(rows) for c in range(cols)
                if grid[r][c] == 2)
    priority = [(-1, 0), (0, 1), (1, 0), (0, -1),
                (-1, 1), (1, 1), (1, -1), (-1, -1)]
    distances = {goal: 0}
    queue = deque([goal])
    while queue:
        r, c = queue.popleft()
        for dr, dc in priority:
            nr, nc = r + dr, c + dc
            if (0 <= nr < rows and 0 <= nc < cols
                    and grid[nr][nc] != 1 and (nr, nc) not in distances):
                distances[nr, nc] = distances[r, c] + 1
                queue.append((nr, nc))
    values = [[1 if grid[r][c] == 1 else
               distances[(r, c)] + 2 if (r, c) in distances else 0
               for c in range(cols)] for r in range(rows)]
    r, c = start[0] - 1, start[1] - 1
    path = []
    if (r, c) in distances:
        path.append(start)
        while (r, c) != goal:
            for dr, dc in priority:
                nr, nc = r + dr, c + dc
                if distances.get((nr, nc)) == distances[r, c] - 1:
                    r, c = nr, nc
                    path.append((r + 1, c + 1))
                    break
    return values, path


def check(grid, start):
    original = [row[:] for row in grid]
    with redirect_stdout(StringIO()):
        actual = planner(grid, *start)
    assert actual == reference(grid, start), (grid, start)
    assert grid == original, "Input map was modified"
    return actual


def read_matrix(file):
    return [list(map(int, line.split())) for line in file.read_text().splitlines()]


def main():
    folder = Path(__file__).resolve().parent
    for name, grid, start, expected_steps in (
        ("small", SMALL_MAP, (13, 2), 19),
        ("big", loadmat(folder / "maze.mat")["map"].tolist(), (45, 4), 2233),
    ):
        values, path = check(grid, start)
        assert len(path) - 1 == expected_steps
        if name == "small":
            assert path == PDF_TRAJECTORY
        assert read_matrix(folder / "outputs" / (name + "_value_map.txt")) == values
        assert read_matrix(folder / "outputs" / (name + "_trajectory.txt")) == [list(p) for p in path]
        print(name + " maze: reference values, trajectory and exported files PASS")

    rng = random.Random(871)
    empty = 0
    for _ in range(2000):
        h, w = rng.randint(1, 27), rng.randint(1, 27)
        grid = [[int(rng.random() < rng.uniform(.1, .8)) for _ in range(w)]
                for _ in range(h)]
        grid[rng.randrange(h)][rng.randrange(w)] = 2
        start = (rng.randint(1, h), rng.randint(1, w))
        _, path = check(grid, start)
        empty += not path
    print("Random tests: 2000/2000 PASS; empty paths:", empty)

    assert planner([[2]], 1, 1) == ([[2]], [(1, 1)])
    with redirect_stdout(StringIO()):
        assert planner([[2, 1, 0]], 1, 3)[1] == []
        assert planner([[2, 1]], 1, 2)[1] == []
        assert planner([[2]], 0, 1)[1] == []
        assert planner([[0]], 1, 1)[1] == []
    for grid, start in [([], (1, 1)), ([[2, 0], [0]], (1, 1)),
                        ([[2, 2]], (1, 1)), ([[2, 3]], (1, 1)),
                        ([[2, 0]], (1, 1.5))]:
        try:
            planner(grid, *start)
        except ValueError:
            pass
        else:
            raise AssertionError("Malformed input was not rejected")
    print("Edge cases: PASS")


if __name__ == "__main__":
    main()
