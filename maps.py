"""Read, validate, generate and save maps used by the bonus tools."""
from pathlib import Path
import random
import re

def validate_map(env):
    if not env or not env[0]:
        return ["Map is empty."]
    if any(len(row) != len(env[0]) for row in env):
        return ["Map must be rectangular."]
    if any(cell not in (0, 1, 2) for row in env for cell in row):
        return ["Map entries must be 0, 1 or 2."]
    if sum(cell == 2 for row in env for cell in row) != 1:
        return ["Map must have exactly one goal."]
    return []

def checked(env):
    problems = validate_map(env)
    if problems:
        raise ValueError(problems[0])
    return env

def load_map(path, variable="map"):
    path = Path(path)
    if path.suffix.lower() == ".mat":
        from scipy.io import loadmat
        data = loadmat(path)
        if variable not in data:
            raise ValueError(f"Missing MATLAB variable: {variable}")
        return checked(data[variable].tolist())
    lines = path.read_text(encoding="utf-8-sig").splitlines()
    filled = any(line.strip().lower().startswith("# filled") for line in lines)
    env = []
    for line in lines:
        line = line.split("#", 1)[0].strip()
        line = re.sub(r"^map\s*=", "", line, flags=re.I)
        words = re.sub(r"[,;\[\]]", " ", line).split()
        if not words:
            continue
        try:
            row = [int(word) for word in words]
        except ValueError as exc:
            raise ValueError(f"Invalid map row: {line}") from exc
        env.append([0 if filled and v > 2 else v for v in row])
    return checked(env)

def load_start(path):
    path = Path(path)
    if path.suffix.lower() == ".mat":
        return None
    for line in path.read_text(encoding="utf-8-sig").splitlines():
        match = re.fullmatch(r"\s*#\s*start\s+(\d+)\s+(\d+)\s*", line, re.I)
        if match:
            return tuple(map(int, match.groups()))
    return None

def save_map(path, env, start=None, filled=False):
    with Path(path).open("w", encoding="utf-8") as f:
        if start is not None:
            f.write(f"# start {start[0]} {start[1]}\n")
        if filled:
            f.write("# filled: values above 2 represent free cells\n")
        for row in env:
            f.write(" ".join(str(v) for v in row) + "\n")

def free_cells(env):
    return [(r+1, c+1) for r, row in enumerate(env)
            for c, cell in enumerate(row) if cell == 0]

def copy_with_goal(env, r, c):
    if not (1 <= r <= len(env) and 1 <= c <= len(env[0])):
        raise ValueError("Goal is outside the map.")
    if env[r-1][c-1] == 1:
        raise ValueError("Goal cannot be on an obstacle.")
    result = [[0 if v == 2 else v for v in row] for row in env]
    result[r-1][c-1] = 2
    return result

def _place(env, rng):
    cells = free_cells(env)
    if len(cells) < 2:
        raise ValueError("At least two free cells are needed.")
    goal, start = rng.sample(cells, 2)
    env[goal[0]-1][goal[1]-1] = 2
    return env, *start

def make_block_map(rows, cols, num_blocks=16, seed=None):
    if rows < 2 or cols < 2 or num_blocks < 0:
        raise ValueError("Dimensions must be at least 2 and block count nonnegative.")
    rng = random.Random(seed)
    env = [[0]*cols for _ in range(rows)]
    for _ in range(num_blocks):
        h, w = rng.randint(1, min(3, rows)), rng.randint(1, min(6, cols))
        top, left = rng.randrange(rows-h+1), rng.randrange(cols-w+1)
        for r in range(top, top+h):
            for c in range(left, left+w):
                env[r][c] = 1
    return _place(env, rng)

def make_random_map(rows, cols, obstacle_probability=0.25, seed=None):
    if rows < 2 or cols < 2 or not 0 <= obstacle_probability <= 1:
        raise ValueError("Invalid dimensions or obstacle probability.")
    rng = random.Random(seed)
    env = [[int(rng.random() < obstacle_probability) for _ in range(cols)]
           for _ in range(rows)]
    return _place(env, rng)
