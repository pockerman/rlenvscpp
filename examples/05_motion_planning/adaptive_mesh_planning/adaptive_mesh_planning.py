"""Planning a path across a warehouse on a mesh that is fine only near the obstacles.

A uniform grid needs small cells everywhere to resolve the door in the wall; an adaptive mesh
starts from 1 m elements and splits only those that an obstacle's edge passes through, down to
the same 12.5 cm. The example builds both maps of the same warehouse, runs A* and Theta* on each,
and compares how many cells they have, how long the paths are and how much work the searches do.

The warehouse is bitsim.worlds.BoxWorld.warehouse(), shared with the grid_planning and rrt
examples.

The Python version of adaptive_mesh_planning.cpp; it prints the same.

Usage: python adaptive_mesh_planning.py
"""

import math

from bitsim.planning import a_star_grid, a_star_mesh, bfs_mesh, theta_star_grid, theta_star_mesh
from bitsim.worlds import BoxWorld
from bitsim.printing import print_title

ROOT = 1.0    # the side of the root elements of the mesh [m]
FINE = 0.125  # the finest elements, and the cells of the uniform grid [m]


def grid_path_length(grid, start, goal, cells):
    """The length of a path from start through the centres of the cells to goal [m], as a
    MeshPath measures it, so the two maps compare fairly"""
    points = [tuple(start)] + [tuple(grid.to_world(c)) for c in cells] + [tuple(goal)]
    return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(points, points[1:]))


def near_path(points, p):
    """Whether the point is within half a character of the path"""
    for a, b in zip(points, points[1:]):
        dx, dy = b[0] - a[0], b[1] - a[1]
        length2 = dx * dx + dy * dy
        t = ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / length2 if length2 > 0.0 else 0.0
        t = min(max(t, 0.0), 1.0)
        # a character is FINE wide and 2 FINE high
        ex = (a[0] + t * dx - p[0]) / FINE
        ey = (a[1] + t * dy - p[1]) / (2.0 * FINE)
        if abs(ex) <= 0.5 and abs(ey) <= 0.5:
            return True
    return False


def draw(world, adaptive, path):
    """The warehouse from above, one character FINE wide and 2 FINE high: # where the robot's
    centre cannot be, the level of the free element there, from 0 for a 1 m element to 3 for a
    12.5 cm one, * the path, S and G the start and the goal"""
    mesh = adaptive.mesh
    cols = round(world.width / FINE)
    rows = round(world.height / (2.0 * FINE))

    def at(q, c, r):
        return int(q[0] / FINE) == c and int(q[1] / (2.0 * FINE)) == r

    for r in range(rows - 1, -1, -1):
        line = ""
        for c in range(cols):
            p = ((c + 0.5) * FINE, (r + 0.5) * 2.0 * FINE)
            e = adaptive.find_element(p)
            free = adaptive.is_free(e)
            ch = str(mesh.element(e).level) if free else "#"
            if free and near_path(path, p):
                ch = "*"
            if at(world.start, c, r):
                ch = "S"
            if at(world.goal, c, r):
                ch = "G"
            line += ch
        print("  " + line)


def report(map_name, search, found, length, n_expanded):
    head = f"  {map_name:<10}{search:<22}"
    if not found:
        print(head + "no path")
        return
    print(f"{head}{length:7.2f} m{n_expanded:10d}")


def main():
    world = BoxWorld.warehouse()
    start, goal = world.start, world.goal
    grid = world.occupancy_grid(FINE)
    adaptive = world.adaptive_map(ROOT, FINE)
    mesh = adaptive.mesh

    print_title("1. Two maps of the warehouse")
    print(f"  uniform grid   {grid.n_cols * grid.n_rows} cells of {FINE:g} m, "
          f"{grid.n_occupied} occupied")
    print(f"  adaptive mesh  {mesh.n_elements} elements from {ROOT:g} m down to {FINE:g} m, "
          f"{adaptive.n_occupied} occupied")
    per_level = [0] * (mesh.max_level + 1)
    for e in range(mesh.n_elements):
        per_level[mesh.element(e).level] += 1
    for level, count in enumerate(per_level):
        print(f"    level {level}  {math.ldexp(ROOT, -level):6.4f} m  {count:4d} elements")
    print(f"  {len(mesh.hanging_nodes)} hanging nodes, where a side meets two finer elements\n")
    a_star = a_star_mesh(adaptive, start, goal)
    draw(world, adaptive, a_star.points)

    print_title("2. How the searches compare")
    print("  map       search                 length  expanded")
    s = grid.to_cell(start[0], start[1])
    g = grid.to_cell(goal[0], goal[1])
    grid_a_star = a_star_grid(grid, s, g)
    grid_theta = theta_star_grid(grid, s, g)
    report("uniform", "A*", grid_a_star.found,
           grid_path_length(grid, start, goal, grid_a_star.path), grid_a_star.n_expanded)
    report("uniform", "Theta* (any angle)", grid_theta.found,
           grid_path_length(grid, start, goal, grid_theta.path), grid_theta.n_expanded)
    bfs = bfs_mesh(adaptive, start, goal)
    theta = theta_star_mesh(adaptive, start, goal)
    report("adaptive", "breadth-first", bfs.found, bfs.length, bfs.n_expanded)
    report("adaptive", "A*", a_star.found, a_star.length, a_star.n_expanded)
    report("adaptive", "Theta* (any angle)", theta.found, theta.length, theta.n_expanded)

    print_title("3. Theta* on the adaptive mesh")
    draw(world, adaptive, theta.points)
    corners = "".join(f" ({p[0]:.3f}, {p[1]:.3f})" for p in theta.points)
    print(f"\n  {len(theta.points)} points:{corners}")

    print_title("4. A robot that is too wide for the door")
    wide = world.adaptive_map(ROOT, FINE, 0.45)
    none = a_star_mesh(wide, start, goal)
    report("adaptive", "A*, radius 0.45 m", none.found, none.length, none.n_expanded)


if __name__ == "__main__":
    main()
