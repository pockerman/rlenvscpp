"""Planning a path across the warehouse of the grid_planning example with a rapidly exploring
random tree.

The tree does not cut the floor into cells: it grows branches into random points of the free
space until one reaches the goal. The example draws the tree and its path, shortens the path,
and compares runs with different seeds and branch lengths with the path of A*.

The warehouse is bitsim.worlds.BoxWorld.warehouse(), shared with the grid_planning example.

The Python version of rrt.cpp; it prints the same.

Usage: python rrt.py
"""

import math

from bitsim.planning import RRT, a_star_grid
from bitsim.worlds import BoxWorld
from bitsim.printing import print_title

CELL = 0.1

# The warehouse of the grid_planning example; the tree needs only its point test, is_free()
WORLD = BoxWorld.warehouse()
START = WORLD.start
GOAL = WORLD.goal


def draw(tree, path):
    """The warehouse, 0.2 m a character: # an obstacle, . a node of the tree, * the path"""
    cols = int(WORLD.width / 0.2)
    rows = int(WORLD.height / 0.2)
    canvas = [[" "] * cols for _ in range(rows)]

    def put(p, ch):
        canvas[min(rows - 1, int(p[1] / 0.2))][min(cols - 1, int(p[0] / 0.2))] = ch

    for r in range(rows):
        for c in range(cols):
            x, y = (c + 0.5) * 0.2, (r + 0.5) * 0.2
            if any(b.x0 <= x <= b.x1 and b.y0 <= y <= b.y1 for b in WORLD.obstacles):
                canvas[r][c] = "#"
    for node in tree.tree:
        put(node.p, ".")
    # The path, every 5 cm along each segment
    for a, b in zip(path, path[1:]):
        n = max(1, int(math.hypot(b[0] - a[0], b[1] - a[1]) / 0.05))
        for k in range(n + 1):
            t = k / n
            put((a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])), "*")
    put(START, "S")
    put(GOAL, "G")
    for r in range(rows - 1, -1, -1):
        print("  |" + "".join(canvas[r]) + "|")


def main():
    # A* on the same warehouse, cut into cells and grown by the robot's radius, to compare with
    grid = WORLD.occupancy_grid(CELL)
    a_star = a_star_grid(grid, grid.to_cell(*START), grid.to_cell(*GOAL))
    box = ((0.0, 0.0), (WORLD.width, WORLD.height))

    print_title("1. A tree, its path, and the path shortened")
    tree = RRT(*box, WORLD.is_free)
    if not tree.plan(START, GOAL):
        print("  the tree did not reach the goal")
        return
    path = tree.path()
    shorter = tree.shortcut(path)
    print(f"  {tree.n_iterations} iterations, {len(tree.tree)} nodes; the path has {len(path)} "
          f"points, shortened {len(shorter)}\n")
    draw(tree, shorter)
    print(f"\n  path of the tree  {RRT.length(path):.2f} m\n  shortened         "
          f"{RRT.length(shorter):.2f} m\n  A* on the grid    {a_star.cost:.2f} m")

    print_title("2. Every seed finds another path")
    print("  seed  iterations   nodes   path [m]   shortened [m]")
    for seed in range(1, 6):
        run = RRT(*box, WORLD.is_free, RRT.Parameters(), seed)
        if not run.plan(START, GOAL):
            print(f"{seed:>6}  no path")
            continue
        print(f"{seed:>6}{run.n_iterations:>12}{len(run.tree):>8}{RRT.length(run.path()):>11.2f}"
              f"{RRT.length(run.shortcut(run.path())):>16.2f}")

    print_title("3. The length of the branches")
    print("  step [m]  iterations   nodes   path [m]")
    for step in (0.05, 0.2, 0.5, 1.0):
        parameters = RRT.Parameters()
        parameters.step = step
        run = RRT(*box, WORLD.is_free, parameters)
        found = run.plan(START, GOAL)
        line = f"{step:>10.2f}{run.n_iterations:>12}{len(run.tree):>8}"
        line += f"{RRT.length(run.path()):>11.2f}" if found else "    no path"
        print(line)


if __name__ == "__main__":
    main()
