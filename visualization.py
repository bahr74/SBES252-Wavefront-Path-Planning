"""
visualization.py
================
Plotting functions (Matplotlib). These are NOT part of the algorithm.
All coordinates are 1-based, the same as planner().
"""

import matplotlib
matplotlib.use("Agg")                      # draw to files, no window needed
import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap
from matplotlib.patches import Patch

# Colour codes used inside the picture
PIC_FREE = 0
PIC_OBSTACLE = 1
PIC_PATH = 2
PIC_START = 3
PIC_GOAL = 4

COLORS = ["white", "#00008B", "#8B0000", "#1E90FF", "#32CD32"]
#          free     obstacle   path       start      goal


def find_goal_1based(env_map):
    """Return the (row, column) of the goal, 1-based (plain loops)."""
    for r in range(len(env_map)):
        for c in range(len(env_map[0])):
            if env_map[r][c] == 2:
                return (r + 1, c + 1)
    return None


def plot_trajectory(env_map, trajectory, title, filename, show_grid=False):
    """Draw obstacles, free space, trajectory, start and goal, and save a PNG."""
    rows = len(env_map)
    cols = len(env_map[0])

    # Build a picture: one colour code per cell
    picture = []
    for r in range(rows):
        row = []
        for c in range(cols):
            if env_map[r][c] == 1:
                row.append(PIC_OBSTACLE)
            else:
                row.append(PIC_FREE)
        picture.append(row)

    for (r, c) in trajectory:
        picture[r - 1][c - 1] = PIC_PATH

    goal = find_goal_1based(env_map)
    if goal is not None:
        picture[goal[0] - 1][goal[1] - 1] = PIC_GOAL
    if len(trajectory) > 0:
        start = trajectory[0]
        picture[start[0] - 1][start[1] - 1] = PIC_START

    size = 10 if rows > 100 else 8
    fig, ax = plt.subplots(figsize=(size, size * rows / cols + 0.8))
    # extent makes the axis numbers start at 1 (like the PDF)
    ax.imshow(picture, cmap=ListedColormap(COLORS), vmin=0, vmax=4,
              interpolation="nearest",
              extent=(0.5, cols + 0.5, rows + 0.5, 0.5))

    # Big round markers so the start and goal are easy to see on large mazes
    marker_size = 70 if rows > 100 else 150
    if len(trajectory) > 0:
        ax.scatter([trajectory[0][1]], [trajectory[0][0]], s=marker_size,
                   color=COLORS[PIC_START], edgecolor="black", zorder=5)
    if goal is not None:
        ax.scatter([goal[1]], [goal[0]], s=marker_size,
                   color=COLORS[PIC_GOAL], edgecolor="black", zorder=5)

    if show_grid:
        ax.set_xticks([x + 0.5 for x in range(0, cols + 1)], minor=True)
        ax.set_yticks([y + 0.5 for y in range(0, rows + 1)], minor=True)
        ax.grid(which="minor", color="gray", linewidth=0.5)
        ax.tick_params(which="minor", length=0)

    if rows < 100:                         # whole-number ticks on small maps
        ax.set_xticks(range(1, cols + 1, 1 if cols <= 25 else 5))
        ax.set_yticks(range(1, rows + 1, 1 if rows <= 25 else 5))
    ax.set_title(title)
    ax.set_xlabel("Column")
    ax.set_ylabel("Row")

    legend_items = [
        Patch(facecolor=COLORS[PIC_OBSTACLE], edgecolor="black", label="Obstacle"),
        Patch(facecolor=COLORS[PIC_FREE], edgecolor="black", label="Free space"),
        Patch(facecolor=COLORS[PIC_PATH], edgecolor="black", label="Trajectory"),
        Patch(facecolor=COLORS[PIC_START], edgecolor="black", label="Start"),
        Patch(facecolor=COLORS[PIC_GOAL], edgecolor="black", label="Goal"),
    ]
    ax.legend(handles=legend_items, loc="upper center",
              bbox_to_anchor=(0.5, -0.08), ncol=5, frameon=False)

    fig.tight_layout()
    fig.savefig(filename, dpi=150)
    plt.close(fig)


def plot_value_map(value_map, trajectory, title, filename):
    """Small maps only: draw the wavefront number inside every cell
    (like page 2 of the PDF). The trajectory cells are red."""
    rows = len(value_map)
    cols = len(value_map[0])

    on_path = {}
    for (r, c) in trajectory:
        on_path[(r, c)] = True

    fig, ax = plt.subplots(figsize=(cols * 0.5 + 1, rows * 0.5 + 1))
    ax.set_xlim(0.5, cols + 0.5)
    ax.set_ylim(rows + 0.5, 0.5)
    ax.set_aspect("equal")

    for r in range(1, rows + 1):
        for c in range(1, cols + 1):
            value = value_map[r - 1][c - 1]
            if value == 1:
                color = "#8c8c8c"           # obstacle (grey)
            elif value == 2:
                color = "#228B22"           # goal (green)
            elif (r, c) in on_path:
                color = "#ff2a00"           # trajectory (red)
            else:
                color = "white"
            ax.add_patch(plt.Rectangle((c - 0.5, r - 0.5), 1, 1,
                                       facecolor=color, edgecolor="black",
                                       linewidth=0.6))
            if value != 1 and value != 0:
                ax.text(c, r, str(value), ha="center", va="center", fontsize=8)

    ax.set_xticks(range(1, cols + 1))
    ax.set_yticks(range(1, rows + 1))
    ax.tick_params(labelsize=7)
    ax.set_title(title)
    fig.tight_layout()
    fig.savefig(filename, dpi=150)
    plt.close(fig)
