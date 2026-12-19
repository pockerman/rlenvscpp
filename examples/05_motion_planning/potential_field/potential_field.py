"""Planning with an artificial potential field.

The goal pulls the robot and the obstacles push it, and the robot rolls downhill along the sum.
In an open room that is all it takes. Where the pull and the pushes cancel the robot stops in a
local minimum short of the goal: the example builds a cup that traps it, walks it out at random,
and then crosses the warehouse of the grid_planning and rrt examples the same way.

The field is bitsim.planning.PotentialField over a bitsim.worlds.BoxWorld.

The Python version of potential_field.cpp; it prints the same.

Usage: python potential_field.py
"""

import math

from bitsim.planning import RRT, PotentialField, a_star_grid
from bitsim.worlds import BoxWorld
from bitsim.printing import print_title

Box = BoxWorld.Box
Status = PotentialField.Status

# An 8 x 5 m room with three boxes, none of them square across the way to the goal
ROOM = BoxWorld(8.0, 5.0, [Box(2.0, 2.2, 3.0, 3.2), Box(4.2, 0.6, 5.0, 1.8),
                           Box(5.0, 3.2, 5.8, 4.4)], 0.25, (0.7, 0.7), (7.2, 3.2))

# A cup open towards the start, with the goal straight behind it
CUP = BoxWorld(8.0, 5.0, [Box(4.0, 1.0, 4.3, 4.0),   # the bottom of the cup
                          Box(3.0, 1.0, 4.0, 1.3),   # its lower side
                          Box(3.0, 3.7, 4.0, 4.0)],  # its upper side
               0.25, (0.7, 2.5), (7.3, 2.5))

# The warehouse of the grid_planning and rrt examples
WAREHOUSE = BoxWorld.warehouse()

# How far the escape walks of sections 4 and 5 may go before plan() gives up
MAX_STEPS = 100000

STATUS = {Status.REACHED: "reached", Status.LOCAL_MINIMUM: "local minimum",
          Status.MAX_STEPS: "out of steps"}


def distance(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def closest(field, path):
    """The closest the robot's edge came to an obstacle or a wall along a path [m]"""
    return min(field.clearance(p) for p in path)


def a_star_length(world):
    """The length of the A* path on the world cut into 10 cm cells, to compare with [m]"""
    grid = world.occupancy_grid(0.1)
    return a_star_grid(grid, grid.to_cell(*world.start), grid.to_cell(*world.goal)).cost


def the_way(world, path):
    """The way a path with random walks found: its loops cut out, then shortened along straight
    free segments the way RRT.shortcut shortens a tree's path"""
    straight = RRT((0.0, 0.0), (world.width, world.height), world.is_free)
    return straight.shortcut(PotentialField.remove_loops(path, 0.05))


def draw(world, visited, way, minima):
    """The world, 0.2 m a character: # an obstacle, . where the robot went, * the way it found,
    x a local minimum, S the start, G the goal"""
    cols = int(world.width / 0.2)
    rows = int(world.height / 0.2)
    canvas = [[" "] * cols for _ in range(rows)]

    def put(p, ch):
        c = min(max(int(p[0] / 0.2), 0), cols - 1)
        r = min(max(int(p[1] / 0.2), 0), rows - 1)
        canvas[r][c] = ch

    for r in range(rows):
        for c in range(cols):
            x, y = (c + 0.5) * 0.2, (r + 0.5) * 0.2
            if any(b.x0 <= x <= b.x1 and b.y0 <= y <= b.y1 for b in world.obstacles):
                canvas[r][c] = "#"
    for p in visited:
        put(p, ".")
    # the way, every 5 cm along each segment
    for a, b in zip(way, way[1:]):
        n = max(1, int(distance(a, b) / 0.05))
        for k in range(n + 1):
            t = k / n
            put((a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])), "*")
    for m in minima:
        put(m, "x")
    put(world.start, "S")
    put(world.goal, "G")
    for r in range(rows - 1, -1, -1):
        print("  |" + "".join(canvas[r]) + "|")


def escape(world, rho_0):
    """Plain descent, then descent with random walks out of the minima, for five seeds"""
    parameters = PotentialField.Parameters()
    parameters.rho_0 = rho_0
    stuck = PotentialField(world, parameters).plan()
    end = stuck.path[-1]
    print(f"  plain descent: {STATUS[stuck.status]} at ({end[0]:.2f}, {end[1]:.2f}), "
          f"{distance(end, world.goal):.2f} m from the goal\n")

    print("  seed  escapes   steps   walked [m]   the way [m]")
    parameters.max_escapes = 50
    parameters.max_steps = MAX_STEPS
    shown, shown_seed = None, 0
    for seed in range(1, 6):
        parameters.seed = seed
        r = PotentialField(world, parameters).plan()
        line = f"{seed:>6}{r.n_escapes:>9}{r.n_steps:>8}{PotentialField.length(r.path):>13.2f}"
        if r.status == Status.REACHED:
            line += f"{PotentialField.length(the_way(world, r.path)):>14.2f}"
        else:
            line += f"   {STATUS[r.status]}"
        print(line)
        # draw the seed that got there quickest
        if r.status == Status.REACHED and (shown_seed == 0 or r.n_steps < shown.n_steps):
            shown, shown_seed = r, seed
    print(f"  A* on a 10 cm grid: {a_star_length(world):.2f} m")
    if shown_seed != 0:
        print(f"\nSeed {shown_seed}:\n")
        draw(world, shown.path, the_way(world, shown.path), shown.minima)


def main():
    print_title("1. Rolling down the field of an open room")
    room = PotentialField(ROOM)
    r = room.plan()
    print(f"  {STATUS[r.status]} in {r.n_steps} steps of {room.parameters.step * 100:.2f} cm\n")
    draw(ROOM, [], r.path, r.minima)
    print(f"\n  path               {PotentialField.length(r.path):.2f} m\n"
          f"  straight line      {distance(ROOM.start, ROOM.goal):.2f} m\n"
          f"  A* on a 10 cm grid {a_star_length(ROOM):.2f} m\n"
          f"  closest to a box   {closest(room, r.path):.2f} m")

    print_title("2. How far, and how hard, the obstacles push")
    print("  rho_0 [m]   eta   status          path [m]   closest [m]")

    def row(rho_0, eta):
        parameters = PotentialField.Parameters()
        parameters.rho_0 = rho_0
        parameters.eta = eta
        field = PotentialField(ROOM, parameters)
        result = field.plan()
        length = PotentialField.length(PotentialField.remove_loops(result.path, 0.05))
        print(f"{rho_0:>11.2f}{eta:>6.2f}   {STATUS[result.status]:<15}{length:>9.2f}"
              f"{closest(field, result.path):>14.2f}")

    for rho_0 in (0.1, 0.25, 0.5, 1.0):
        row(rho_0, 0.05)
    for eta in (0.01, 0.2):
        row(1.0, eta)

    print_title("3. A cup: a local minimum")
    cup_parameters = PotentialField.Parameters()
    cup_parameters.rho_0 = 0.25
    cup = PotentialField(CUP, cup_parameters)
    trapped = cup.plan()
    last = trapped.path[-1]
    print(f"  {STATUS[trapped.status]} at ({last[0]:.2f}, {last[1]:.2f}) after {trapped.n_steps} "
          f"steps, {distance(last, CUP.goal):.2f} m from the goal\n")
    draw(CUP, [], trapped.path, trapped.minima)
    # The robot steps back and forth over the point where the forces cancel; find it by halving
    # the stretch of the line y = 2.5 between where the force pushes forwards and backwards
    forwards = CUP.start[0]
    backwards = last[0] + cup.parameters.step
    for _ in range(40):
        x = 0.5 * (forwards + backwards)
        if cup.force((x, 2.5))[0] > 0.0:
            forwards = x
        else:
            backwards = x
    m = (0.5 * (forwards + backwards), 2.5)
    pull = cup.attractive_force(m)
    push = cup.repulsive_force(m)
    total = [0.0 if abs(t) < 5.0e-4 else t for t in cup.force(m)]  # no -0.000 for what rounds to 0
    print(f"\n  the forces cancel at ({m[0]:.3f}, {m[1]:.3f}), {cup.clearance(m):.3f} m from the cup\n"
          "                      x        y\n"
          f"  the goal's pull {pull[0]:>8.3f} {pull[1]:>8.3f}\n"
          f"  the cup's push  {push[0]:>8.3f} {push[1]:>8.3f}\n"
          f"  the sum         {total[0]:>8.3f} {total[1]:>8.3f}")

    print_title("4. Walking out of the cup at random")
    escape(CUP, 0.25)

    print_title("5. Across the warehouse")
    escape(WAREHOUSE, 0.1)


if __name__ == "__main__":
    main()
