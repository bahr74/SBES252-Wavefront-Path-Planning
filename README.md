# SBES 252 - Project 1: Wavefront Path Planning

The planner uses eight equally weighted neighbouring moves, with the direction priority in the assignment. The implementation in planner.py does not use any path-finding library. Coordinates are 1-based, as in the assignment examples.

## Run

Install Python 3, then run:

    python -m pip install scipy matplotlib
    python main.py

The program solves the small 14 x 20 environment and the provided 242 x 242 maze. SciPy is used only to load maze.mat; Matplotlib is used only for figures.

## Files

- planner.py: required planner(map, start_row, start_column) function.
- main.py: both examples, output generation and printing.
- visualization.py: maze and value-map figures.
- maze.mat: unchanged original maze.
- test_planner.py: optional verification, separate from the planner.
- outputs/: generated numeric matrices, paths, three plots and run log.
- report/: editable Word report and corresponding PDF.

Each value map has the same dimensions as its input. Each trajectory file contains two numeric columns (row and column), including the start and goal. Both use whitespace-separated integers. An unreachable or invalid start produces an empty trajectory; malformed grids are rejected.

## Optional tests

    python test_planner.py

To regenerate the execution log as well as the plots and numeric files:

    python main.py > outputs/run_log.txt

The required explanation video is submitted separately by the team.
