"""Run the two environments specified in the assignment."""
from pathlib import Path
from scipy.io import loadmat

from planner import planner
from visualization import plot_trajectory, plot_value_map

SMALL_MAP = [
    [1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1],
    [1, 0, 0, 0, 0, 0, 1, 1, 0, 0, 0, 0, 0, 0, 1, 1, 0, 0, 0, 1],
    [1, 0, 0, 0, 0, 0, 1, 1, 0, 0, 0, 0, 0, 0, 1, 1, 0, 2, 0, 1],
    [1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 0, 0, 0, 1],
    [1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 0, 0, 0, 1],
    [1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 0, 0, 0, 1],
    [1, 0, 0, 0, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0, 1, 1, 0, 0, 0, 1],
    [1, 0, 0, 0, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1],
    [1, 0, 0, 0, 0, 0, 0, 1, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1],
    [1, 0, 0, 0, 0, 0, 0, 1, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1],
    [1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1],
    [1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 0, 0, 0, 0, 1],
    [1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 0, 0, 0, 0, 1],
    [1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1],
]

PDF_TRAJECTORY = [
    (13, 2), (13, 3), (13, 4), (13, 5), (13, 6), (13, 7), (13, 8), (13, 9),
    (13, 10), (13, 11), (12, 12), (11, 13), (10, 14), (9, 15), (8, 16),
    (7, 17), (6, 17), (5, 17), (4, 17), (3, 18),
]

def save_matrix(filename, matrix):
    """Write one row per line with a separator between every number."""
    with open(filename, "w", encoding="utf-8") as f:
        for row in matrix:
            f.write(" ".join(str(value).rjust(4) for value in row) + "\n")


def run_case(name, env_map, start, output_dir):
    value_map, trajectory = planner(env_map, start[0], start[1])
    if not trajectory:
        raise RuntimeError("No path found for " + name)

    save_matrix(output_dir / (name + "_value_map.txt"), value_map)
    save_matrix(output_dir / (name + "_trajectory.txt"), trajectory)

    print(name.upper() + " ENVIRONMENT")
    print("Map size:", len(env_map), "x", len(env_map[0]))
    print("Start:", trajectory[0], "Goal:", trajectory[-1])
    print("Start value:", value_map[start[0] - 1][start[1] - 1])
    print("Trajectory cells:", len(trajectory))
    print("Number of moves:", len(trajectory) - 1)

    if name == "small":
        print("value_map =")
        for row in value_map:
            print(" ".join(str(value).rjust(3) for value in row))
        print("trajectory =")
        for row, col in trajectory:
            print(row, col)
        assert trajectory == PDF_TRAJECTORY
        plot_value_map(value_map, trajectory, "Small maze - value map",
                       output_dir / "small_value_map.png")

    plot_trajectory(env_map, trajectory, name.capitalize() + " maze - trajectory",
                    output_dir / (name + "_maze.png"), show_grid=(name == "small"))
    print()
    return value_map, trajectory


def main():
    folder = Path(__file__).resolve().parent
    output_dir = folder / "outputs"
    output_dir.mkdir(exist_ok=True)
    run_case("small", SMALL_MAP, (13, 2), output_dir)
    big_map = loadmat(folder / "maze.mat")["map"].tolist()
    run_case("big", big_map, (45, 4), output_dir)
    print("Results saved in outputs/")


if __name__ == "__main__":
    main()
