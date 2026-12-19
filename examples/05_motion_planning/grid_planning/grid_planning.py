"""Planning a path for a robot across a warehouse on a grid.

The floor is cut into cells of 10 cm, the shelves and walls are grown by the robot's radius so
that the robot can be planned as a point, and the free cells are searched. The example runs
several grid planners on the same warehouse and compares them: breadth-first search, Dijkstra,
A* (plain, weighted, and axes only), and Theta*, which plans at any angle rather than along the
grid.

The warehouse is bitsim.worlds.BoxWorld.warehouse(), shared with the rrt example.

The Python version of grid_planning.cpp; it prints the same.

Usage: python grid_planning.py
"""

from bitsim.planning import GridCell, a_star_grid, bfs_grid, theta_star_grid
from bitsim.worlds import BoxWorld
from bitsim.printing import print_title

CELL = 0.1  # [m]


def densify(path):
    """The cells a path passes through, with the straight segments of an any-angle path filled
    in so that the corner cells of a Theta* path are joined up"""
    cells = []
    for i, cell in enumerate(path):
        if i == 0:
            cells.append(cell)
            continue
        # step from path[i - 1] to path[i] one cell at a time
        col, row = path[i - 1].col, path[i - 1].row
        dx, dy = abs(cell.col - col), abs(cell.row - row)
        x_inc = 1 if cell.col > col else -1
        y_inc = 1 if cell.row > row else -1
        error = dx - dy
        while (col, row) != (cell.col, cell.row):
            if error > 0:
                col += x_inc
                error -= 2 * dy
            elif error < 0:
                row += y_inc
                error += 2 * dx
            else:
                col += x_inc
                row += y_inc
                error += 2 * dx - 2 * dy
            cells.append(GridCell(col, row))
    return cells


def draw(world, obstacles, grown, path):
    """The warehouse from above, two cells a character: # an obstacle, : where the robot's centre
    cannot go, * the path, S and G the start and the goal"""
    on_path = {(c.col // 2, c.row // 2) for c in densify(path)}
    s = grown.to_cell(*world.start)
    g = grown.to_cell(*world.goal)
    for r in range(grown.n_rows // 2 - 1, -1, -1):
        line = []
        for c in range(grown.n_cols // 2):
            cell = GridCell(2 * c, 2 * r)
            ch = " "
            if not obstacles.is_free(cell):
                ch = "#"
            elif not grown.is_free(cell):
                ch = ":"
            if (c, r) in on_path:
                ch = "*"
            if c == s.col // 2 and r == s.row // 2:
                ch = "S"
            if c == g.col // 2 and r == g.row // 2:
                ch = "G"
            line.append(ch)
        print("  " + "".join(line))


def report(name, result):
    if not result.found:
        print(f"  {name:<26}no path")
        return
    print(f"  {name:<26}{result.cost:>8.2f} m{result.n_expanded:>10} cells expanded")


def main():
    world = BoxWorld.warehouse()
    obstacles = world.occupancy_grid(CELL, 0.0)
    grid = world.occupancy_grid(CELL)  # grown by the robot's radius
    start = grid.to_cell(*world.start)
    goal = grid.to_cell(*world.goal)

    print_title("1. The warehouse and the shortest path")
    print(f"  {grid.n_cols} x {grid.n_rows} cells of {CELL:g} m, {grid.n_occupied} of them too "
          "close to an obstacle\n")
    best = a_star_grid(grid, start, goal)
    draw(world, obstacles, grid, best.path)

    print_title("2. How the searches compare")
    print("  search                        length   expanded")
    report("breadth-first", bfs_grid(grid, start, goal))
    report("Dijkstra (weight 0)", a_star_grid(grid, start, goal, True, 0.0))
    report("A*", best)
    report("weighted A* (weight 3)", a_star_grid(grid, start, goal, True, 3.0))
    report("A*, moves along the axes", a_star_grid(grid, start, goal, False))
    report("Theta* (any angle)", theta_star_grid(grid, start, goal))

    print_title("3. Theta*: a path at any angle")
    any_angle = theta_star_grid(grid, start, goal)
    draw(world, obstacles, grid, any_angle.path)
    print(f"\n  A* along the grid  {best.cost:.2f} m, {len(best.path)} cells\n"
          f"  Theta* any angle   {any_angle.cost:.2f} m, {len(any_angle.path)} corners")

    print_title("4. A robot that is too wide for the door")
    wide = world.occupancy_grid(CELL, 0.45)
    report("A*, robot radius 0.45 m", a_star_grid(wide, start, goal))


if __name__ == "__main__":
    main()
