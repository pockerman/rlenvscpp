"""Building a map before planning a path.

A robot does not start with the warehouse; it has to measure it. This example drives a robot to
a set of vantage points, takes a 360 degree range scan at each by ray-casting the true
BoxWorld.warehouse() geometry with a little noise, and folds the beams into a probabilistic
occupancy grid (log-odds). It then thresholds and grows the built map into an OccupancyGrid and
plans A* across it, exactly as the grid_planning example does on the known map.

The Python version of occupancy_mapping.cpp; it prints the same. It draws the noise with
bitsim.random, the C++ generators, so that the scans are those of the C++ version.

Usage: python occupancy_mapping.py
"""

import copy
import math

from bitsim.planning import GridCell, OccupancyGrid, ProbabilityGrid, a_star_grid
from bitsim.worlds import BoxWorld
from bitsim.printing import print_title
from bitsim.random import MT19937, NormalDistribution

CELL = 0.1  # [m]
MARGIN = 0.5  # [m] the map reaches this far past the walls, to capture them

# The map's cells start half a cell off the warehouse's 10 cm layout, so the faces of the
# shelves fall mid-cell. Aligned, every face would sit on a cell boundary and the range noise
# would split its hits between two cells, fattening each obstacle by a cell. Try 0.0
MAP_OFFSET = CELL / 2.0
ORIGIN = -MARGIN + MAP_OFFSET  # [m] the lower left corner of the map

MAX_RANGE = 6.0  # [m] the sensor's reach
N_BEAMS = 180  # beams in one 360 degree scan
NOISE_STD = 0.02  # [m] range noise
SCAN_STEP = 0.5  # [m] the grid of vantage points
SCAN_CLEAR = 0.3  # [m] keep the sensor this clear of obstacles


def scan_poses(world):
    """The poses the robot scans from: a grid of points in the free space"""
    poses = []
    y = SCAN_STEP
    while y < world.height:
        x = SCAN_STEP
        while x < world.width:
            if world.is_free((x, y), SCAN_CLEAR):
                poses.append((x, y, 0.0))
            x += SCAN_STEP
        y += SCAN_STEP
    return poses


def map_the_warehouse(world, grid):
    """Build the map: at every pose, cast N_BEAMS rays against the true geometry, add noise, and
    fold the scan into the probabilistic grid"""
    rng = MT19937(1)
    noise = NormalDistribution(0.0, NOISE_STD)
    bearings = [2.0 * math.pi * i / N_BEAMS for i in range(N_BEAMS)]
    for pose in scan_poses(world):
        ranges = []
        for bearing in bearings:
            beam = world.ray_cast((pose[0], pose[1]), pose[2] + bearing, MAX_RANGE)
            ranges.append(max(0.0, beam.distance + noise(rng)) if beam.hit else MAX_RANGE)
        grid.integrate_scan(pose, bearings, ranges, MAX_RANGE)


def quads(cols, rows):
    """The 2 x 2 blocks of cells a character stands for, from the top row down"""
    for r in range(rows - 1, -1, -1):
        yield r, [(c, [GridCell(2 * c + k % 2, 2 * r + k // 2) for k in range(4)])
                  for c in range(cols)]


def mark(ch, c, r, start, goal):
    if c == start.col // 2 and r == start.row // 2:
        return "S"
    if c == goal.col // 2 and r == goal.row // 2:
        return "G"
    return ch


def draw_map(grid, start, goal):
    """The built map from above, two cells a character, each showing the most occupied of its
    four cells: '#' likely occupied, '.' likely free, ':' seen but unsure, ' ' never seen, S and
    G the start and the goal"""
    for r, row in quads(grid.n_cols // 2, grid.n_rows // 2):
        line = []
        for c, cells in row:
            known = [grid.probability(cell) for cell in cells if grid.is_known(cell)]
            ch = " "
            if known:
                p_max = max(0.0, *known)
                ch = "#" if p_max >= 0.65 else ("." if p_max <= 0.35 else ":")
            line.append(mark(ch, c, r, start, goal))
        print("  " + "".join(line))


def draw_path(obstacles, planning, path, start, goal):
    """A map and its path, two cells a character: '#' an obstacle, ':' grown or never seen,
    '*' the path, S and G"""
    on_path = {(c.col // 2, c.row // 2) for c in path}
    for r, row in quads(planning.n_cols // 2, planning.n_rows // 2):
        line = []
        for c, cells in row:
            obstacle = any(not obstacles.is_free(cell) for cell in cells)
            blocked = any(not planning.is_free(cell) for cell in cells)
            ch = "#" if obstacle else (":" if blocked else " ")
            if (c, r) in on_path:
                ch = "*"
            line.append(mark(ch, c, r, start, goal))
        print("  " + "".join(line))


def inflate(blocked, obstacles, radius):
    """The grid a robot of the given radius is planned on as a point: the cells of blocked, with
    every cell of obstacles grown by a disc of that radius, the exact clearance of a round
    robot"""
    blocked = copy.copy(blocked)
    for row in range(obstacles.n_rows):
        for col in range(obstacles.n_cols):
            cell = GridCell(col, row)
            if not obstacles.is_free(cell):
                x, y = obstacles.to_world(cell)
                blocked.add_circle(x, y, radius)
    return blocked


def true_obstacles(world, n_cols, n_rows):
    """The true warehouse on the same cells as the built map: the boxes, and everything outside
    the walls, which the robot can no more enter than a shelf. A cell whose centre lies on a face
    is counted in, as the built map counts the cell a beam ends on"""
    eps = 1.0e-6
    far = 1.0e3
    grid = OccupancyGrid(n_cols, n_rows, CELL, ORIGIN, ORIGIN)
    for b in world.obstacles:
        grid.add_rectangle(b.x0 - eps, b.y0 - eps, b.x1 + eps, b.y1 + eps)
    w, h = world.width, world.height
    grid.add_rectangle(-far, -far, eps, far)  # left of the warehouse
    grid.add_rectangle(w - eps, -far, far, far)  # right
    grid.add_rectangle(-far, -far, far, eps)  # below
    grid.add_rectangle(-far, h - eps, far, far)  # above
    return grid


def main():
    world = BoxWorld.warehouse()
    # the map covers the warehouse and a margin around it, so the outer walls land inside it
    n_cols = int(math.floor((world.width + 2 * MARGIN) / CELL + 0.5))
    n_rows = int(math.floor((world.height + 2 * MARGIN) / CELL + 0.5))
    grid = ProbabilityGrid(n_cols, n_rows, CELL, ORIGIN, ORIGIN)
    map_the_warehouse(world, grid)
    start = grid.to_cell(*world.start)
    goal = grid.to_cell(*world.goal)

    print_title("1. The map built from the scans")
    print(f"  {len(scan_poses(world))} scans of {N_BEAMS} beams, reach {MAX_RANGE:g} m\n")
    draw_map(grid, start, goal)

    print_title("2. Planning on the built map")
    # the sensed obstacles, grown by the robot's radius; unknown cells stay blocked, ungrown
    sensed = grid.to_occupancy_grid(0.5, False)
    built = inflate(grid.to_occupancy_grid(0.5, True), sensed, world.robot_radius)
    built_path = a_star_grid(built, start, goal)
    draw_path(sensed, built, built_path.path, start, goal)

    print_title("3. The built map against the true map")
    # the true warehouse on the same cells, grown the same way, so only the mapping differs
    truth_obstacles = true_obstacles(world, n_cols, n_rows)
    truth = inflate(truth_obstacles, truth_obstacles, world.robot_radius)
    true_path = a_star_grid(truth, start, goal)
    disagree = sum(built.is_free(GridCell(col, row)) != truth.is_free(GridCell(col, row))
                   for row in range(n_rows) for col in range(n_cols))
    print(f"  A* on the built map  {built_path.cost:.2f} m, {built_path.n_expanded} cells expanded")
    print(f"  A* on the true map   {true_path.cost:.2f} m, {true_path.n_expanded} cells expanded")
    print(f"  the two planning grids disagree on {disagree} of {n_cols * n_rows} cells")


if __name__ == "__main__":
    main()
