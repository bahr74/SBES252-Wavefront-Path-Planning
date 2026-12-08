"""Optional A* comparison and dynamic replanning; core planner remains unchanged."""
from heapq import heappop, heappush
from itertools import count
from time import perf_counter
from dataclasses import dataclass
from planner import planner, MOVES
from maps import checked

@dataclass
class Result:
    path: list
    expanded: int
    milliseconds: float
    values: list | None = None

    @property
    def moves(self):
        return len(self.path)-1 if self.path else None

def goal_of(env):
    return next((r+1, c+1) for r, row in enumerate(env)
                for c, v in enumerate(row) if v == 2)

def valid_cell(env, cell):
    r, c = cell
    return 1 <= r <= len(env) and 1 <= c <= len(env[0]) and env[r-1][c-1] != 1

def neighbors(env, cell):
    r, c = cell
    for dr, dc in MOVES:
        nxt = (r+dr, c+dc)
        if valid_cell(env, nxt):
            yield nxt

def chebyshev(a, b):
    return max(abs(a[0]-b[0]), abs(a[1]-b[1]))

def wavefront(env, start):
    t = perf_counter()
    checked(env)
    values, path = planner(env, *start)
    elapsed = (perf_counter()-t)*1000
    expanded = sum(v >= 2 for row in values for v in row)
    return Result(path, expanded, elapsed, values)

def astar(env, start):
    t = perf_counter()
    checked(env)
    goal = goal_of(env)
    if not valid_cell(env, start):
        return Result([], 0, (perf_counter()-t)*1000)
    seq = count()
    frontier = [(chebyshev(start, goal), next(seq), 0, start)]
    distance = {start: 0}
    parent = {}
    closed = set()
    while frontier:
        _, _, g, current = heappop(frontier)
        if current in closed or g != distance[current]:
            continue
        closed.add(current)
        if current == goal:
            path = [goal]
            while path[-1] != start:
                path.append(parent[path[-1]])
            return Result(path[::-1], len(closed), (perf_counter()-t)*1000)
        for nxt in neighbors(env, current):
            if nxt not in closed and g+1 < distance.get(nxt, float("inf")):
                distance[nxt] = g+1
                parent[nxt] = current
                heappush(frontier, (g+1+chebyshev(nxt, goal), next(seq), g+1, nxt))
    return Result([], len(closed), (perf_counter()-t)*1000)

class Robot:
    """Replan from the robot's current cell whenever a map obstacle changes."""
    def __init__(self, env, start, algorithm="wavefront"):
        self.env = [row[:] for row in checked(env)]
        if not valid_cell(self.env, start):
            raise ValueError("Invalid start.")
        self.position = start
        self.history = [start]
        self.algorithm = algorithm
        self.replans = 0
        self.plan()

    def plan(self):
        self.result = (astar if self.algorithm == "astar" else wavefront)(
            self.env, self.position)

    def toggle_obstacle(self, cell):
        r, c = cell
        if not (1 <= r <= len(self.env) and 1 <= c <= len(self.env[0])):
            return False
        if cell == self.position or self.env[r-1][c-1] == 2:
            return False
        self.env[r-1][c-1] = 1 - self.env[r-1][c-1]
        self.replans += 1
        self.plan()
        return True

    def step(self):
        if len(self.result.path) < 2:
            return False
        self.position = self.result.path[1]
        self.history.append(self.position)
        self.result.path = self.result.path[1:]
        return True
