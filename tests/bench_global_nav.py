"""Comparison of the four searches of src/global_nav.py. Owner: Melvyn.

BFS, Dijkstra with a higher cost near the cars, A*, and A* with a turn
penalty run on the same lots, the size of the real one (4 x 5 cells). The
report uses the functions of this file for its maps and its table.

No robot and no camera needed. Start it from the root of the repository:

    python -m tests.bench_global_nav
"""

import numpy as np
from matplotlib.patches import Polygon, Rectangle

from src import common, global_nav

LABELS = {
    "bfs": "BFS",
    "dijkstra_cars": "Dijkstra, cost near cars",
    "astar": "A*",
    "astar_turns": "A* + turn penalty",
}
COLOURS = {                       # one colour per method, same in every figure
    "bfs": "#1f77b4",
    "dijkstra_cars": "#ff7f0e",
    "astar": "#2ca02c",
    "astar_turns": "#9467bd",     # the method of plan(): same as the display
}
GRID_LINE, CAR, EXPLORED = "#bbbbbb", "#222222", "#c6dbef"
ROBOT, TARGET = "#2ca02c", "#d62728"

# A lot on which the methods do not choose the same path: (grid, start, end).
COMPARISON_LOT = (np.array([
    [0, 0, 0, 1, 0],
    [0, 0, 0, 0, 1],
    [0, 0, 1, 0, 0],
    [0, 0, 0, 0, 0],
]), (3, 4), (0, 1))


# --- Measures -----------------------------------------------------------------

def count_turns(cells):
    """Number of changes of direction along a list of cells."""
    moves = [(b[0] - a[0], b[1] - a[1]) for a, b in zip(cells, cells[1:])]
    return sum(a != b for a, b in zip(moves, moves[1:]))


def run(grid, start, end):
    """The four searches on one lot: {method: (cells, explored)}."""
    return {name: global_nav._search(grid, start, end, *settings)
            for name, settings in global_nav.METHODS.items()}


def random_lot(rng):
    """One random lot: 3 to 7 cars, none in the bottom row, and the robot and
    the target in two different free cells. Gives back (grid, start, end)."""
    grid = np.zeros((common.ROWS, common.COLS), dtype=int)
    bays = (common.ROWS - 1) * common.COLS
    cars = rng.choice(bays, rng.integers(3, 8), replace=False)
    grid[cars // common.COLS, cars % common.COLS] = 1
    free = np.argwhere(grid == 0)
    start, end = free[rng.choice(len(free), 2, replace=False)]
    return grid, tuple(map(int, start)), tuple(map(int, end))


def benchmark(count=500, seed=0):
    """Run the four searches on count random lots that have a path.

    Gives back (results, unsolved):
        results   {method: array of count x 3}: moves, turns, cells explored.
        unsolved  number of lots drawn without any path, left out. The four
                  methods always agree on them.
    """
    rng = np.random.default_rng(seed)
    results = {name: [] for name in global_nav.METHODS}
    solved = unsolved = 0
    while solved < count:
        searches = run(*random_lot(rng))
        found = {bool(cells) for cells, _ in searches.values()}
        assert len(found) == 1, "the methods disagree on whether a path exists"
        if found == {False}:
            unsolved += 1
            continue
        solved += 1
        for name, (cells, explored) in searches.items():
            results[name].append((len(cells) - 1, count_turns(cells), len(explored)))
    return {name: np.array(rows) for name, rows in results.items()}, unsolved


def print_table(results):
    """Print the mean of every measure, one line per method."""
    shortest = results["bfs"][:, 0]
    print(f"{'mean per path':26}{'moves':>7}{'turns':>7}{'explored':>10}{'shortest path':>15}")
    for name, rows in results.items():
        moves, turns, explored = rows.mean(axis=0)
        optimal = np.mean(rows[:, 0] == shortest)
        print(f"{LABELS[name]:26}{moves:7.2f}{turns:7.2f}{explored:10.1f}{optimal:15.1%}")


# --- Drawing ------------------------------------------------------------------

def draw_lot(ax, grid, start, path, goal, explored=(), colour=COLOURS["astar_turns"]):
    """Draw a lot in metres: cars, explored cells, path, robot and target.

    start and goal are (x, y) points, path is a list of points like the one
    plan() gives back: without the start.
    """
    c = common.CELL
    for cells, fill in ((explored, EXPLORED), (np.argwhere(grid == 1), CAR)):
        for row, col in cells:
            x, y = common.cell_to_xy(row, col)
            ax.add_patch(Rectangle((x - c / 2, y - c / 2), c, c, color=fill, lw=0))

    theta = 0.0
    if path:
        points = np.array([start, *path])
        ax.plot(points[:, 0], points[:, 1], "-o", color=colour, lw=2.5, ms=4, zorder=3)
        theta = np.arctan2(*(points[1] - points[0])[::-1])
    corners = [(start[0] + 0.07 * np.cos(theta + a), start[1] + 0.07 * np.sin(theta + a))
               for a in (0, 2.5, -2.5)]
    ax.add_patch(Polygon(corners, color=ROBOT, zorder=4))
    ax.plot(*goal, "*", color=TARGET, ms=15, zorder=4)

    ax.set_xticks(np.arange(common.COLS + 1) * c)
    ax.set_yticks(np.arange(common.ROWS + 1) * c)
    ax.grid(color=GRID_LINE)
    ax.set_axisbelow(False)
    ax.set(xlim=(0, common.COLS * c), ylim=(0, common.ROWS * c), aspect="equal",
           xlabel="x (m)", ylabel="y (m)")


def draw_comparison(axes, grid, start, end):
    """One map per method on the same lot, with its measures in the title."""
    for ax, (name, (cells, explored)) in zip(axes, run(grid, start, end).items()):
        points = [common.cell_to_xy(*cell) for cell in cells]
        draw_lot(ax, grid, common.cell_to_xy(*start), points[1:],
                 common.cell_to_xy(*end), explored, COLOURS[name])
        turns = count_turns(cells)
        ax.set_title(f"{LABELS[name]}\n{len(cells) - 1} moves, {turns} "
                     f"turn{'s' if turns != 1 else ''}, {len(explored)} cells explored",
                     fontsize=10)


if __name__ == "__main__":
    table, skipped = benchmark()
    print_table(table)
    print(f"{skipped} more lots had no path: the four methods agree on all of them.")
