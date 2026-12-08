"""Wavefront planning with 8-point connectivity and 1-based coordinates."""

FREE = 0
OBSTACLE = 1
GOAL = 2

# The 8 neighbours as (row_change, column_change).
# The ORDER is the priority recommended in the PDF (used for ties):
#   Up, Right, Down, Left, Upper Right, Lower Right, Lower Left, Upper Left
MOVES = [
    (-1, 0),    # 1. Up
    (0, 1),     # 2. Right
    (1, 0),     # 3. Down
    (0, -1),    # 4. Left
    (-1, 1),    # 5. Upper Right
    (1, 1),     # 6. Lower Right
    (1, -1),    # 7. Lower Left
    (-1, -1),   # 8. Upper Left
]


# Small helper functions
def copy_map(env_map):
    """Copy the input map into a new list of lists of ints.
    (We never change the user's original map.)"""
    rows = len(env_map)
    cols = len(env_map[0])
    value_map = []
    for r in range(rows):
        row = []
        for c in range(cols):
            row.append(int(env_map[r][c]))
        value_map.append(row)
    return value_map


def find_goal(value_map):
    """Search the map for the cell that contains 2.
    Returns (row, column) with 0-based indexes, or None if there is no goal."""
    for r in range(len(value_map)):
        for c in range(len(value_map[0])):
            if value_map[r][c] == GOAL:
                return (r, c)
    return None


# Step 1: wavefront propagation
def propagate_wavefront(value_map, goal_row, goal_col):
    """Fill value_map with wavefront values, starting from the goal.

    The goal already holds 2. Its free neighbours get 3, their free
    neighbours get 4, and so on. All 8 neighbours cost the same (+1).
    A free cell holds 0 only while it is still unvisited, so
    "value == 0" means "not reached yet".
    """
    rows = len(value_map)
    cols = len(value_map[0])

    current_wave = [(goal_row, goal_col)]   # cells that hold the current value
    wave_value = GOAL                       # value of the cells in current_wave

    while len(current_wave) > 0:
        next_wave = []                      # cells found in this round
        wave_value = wave_value + 1         # value to give to the new cells

        for (r, c) in current_wave:
            for (dr, dc) in MOVES:
                nr = r + dr
                nc = c + dc

                # skip neighbours that are outside the map
                if nr < 0 or nr >= rows or nc < 0 or nc >= cols:
                    continue

                # only free, not-yet-visited cells get a value
                if value_map[nr][nc] == FREE:
                    value_map[nr][nc] = wave_value   # mark it NOW so it is
                    next_wave.append((nr, nc))       # never added twice

        current_wave = next_wave


# Step 2: trajectory generation
def generate_trajectory(value_map, start_r, start_c):
    """Walk from the start to the goal, always moving to the neighbour with
    the smallest value. Ties are broken with the MOVES priority order.
    Returns a list of (row, column) with 0-based indexes."""
    rows = len(value_map)
    cols = len(value_map[0])

    r = start_r
    c = start_c
    path = [(r, c)]

    while value_map[r][c] != GOAL:
        best_value = value_map[r][c]
        best_r = r
        best_c = c

        for (dr, dc) in MOVES:              # MOVES is already in priority order
            nr = r + dr
            nc = c + dc
            if nr < 0 or nr >= rows or nc < 0 or nc >= cols:
                continue
            neighbour_value = value_map[nr][nc]

            # values below 2 are obstacles (1) or unreached cells (0): never walk there
            if neighbour_value < GOAL:
                continue

            # strict "<" keeps the FIRST neighbour in the priority list on ties
            if neighbour_value < best_value:
                best_value = neighbour_value
                best_r = nr
                best_c = nc

        if best_r == r and best_c == c:
            raise RuntimeError("No decreasing wavefront neighbour.")

        r = best_r
        c = best_c
        path.append((r, c))

    return path


# Main function required by the assignment
def planner(map, start_row, start_column):
    """[value_map, trajectory] = planner(map, start_row, start_column)

    map           : 2D map (list of lists, or an array) with 0 / 1 / 2
    start_row     : start row,    counted from 1 (as in the PDF)
    start_column  : start column, counted from 1 (as in the PDF)

    Returns
    value_map  : list of lists. Obstacles stay 1, goal stays 2, reachable
                 free cells hold their wavefront value (3, 4, 5, ...).
                 Free cells that the wave cannot reach stay 0.
    trajectory : list of (row, column) tuples, 1-based, from the start
                 to the goal. It is an EMPTY list if the start is invalid
                 (outside the map, an obstacle, or unreachable).
    """
    # Reject malformed maps while retaining the expected 0/1/2 representation.
    if len(map) == 0 or len(map[0]) == 0:
        raise ValueError("Map must not be empty.")
    cols = len(map[0])
    goals = 0
    for row in map:
        if len(row) != cols:
            raise ValueError("Map must be rectangular.")
        for cell in row:
            if cell not in (FREE, OBSTACLE, GOAL):
                raise ValueError("Map values must be 0, 1 or 2.")
            if cell == GOAL:
                goals += 1
    if goals > 1:
        raise ValueError("Map must contain at most one goal.")

    value_map = copy_map(map)
    rows = len(value_map)
    cols = len(value_map[0])

    goal = find_goal(value_map)
    if goal is None:
        print("planner: no goal (value 2) found in the map.")
        return value_map, []

    # Wave propagation (fills value_map in place)
    propagate_wavefront(value_map, goal[0], goal[1])

    # Convert the 1-based start to 0-based indexes
    if start_row != int(start_row) or start_column != int(start_column):
        raise ValueError("Start coordinates must be integers.")
    start_r = int(start_row) - 1
    start_c = int(start_column) - 1

    if start_r < 0 or start_r >= rows or start_c < 0 or start_c >= cols:
        print("planner: the start is outside the map.")
        return value_map, []
    if value_map[start_r][start_c] == OBSTACLE:
        print("planner: the start is inside an obstacle.")
        return value_map, []
    if value_map[start_r][start_c] == FREE:
        print("planner: the start cannot reach the goal.")
        return value_map, []

    path = generate_trajectory(value_map, start_r, start_c)

    # Convert the trajectory back to 1-based coordinates
    trajectory = []
    for (r, c) in path:
        trajectory.append((r + 1, c + 1))

    return value_map, trajectory
