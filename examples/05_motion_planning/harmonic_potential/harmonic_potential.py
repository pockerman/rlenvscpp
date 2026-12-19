"""Planning with a harmonic potential.

A potential that solves Laplace's equation in the free space has no local minima, so a robot that
rolls down it reaches the goal from wherever it starts. The potential is solved for with finite
elements on an adaptive mesh of the world. The example compares it with the potential field of
the potential_field example, which a cup traps, on the same three worlds: an open room, the cup
and the warehouse.

The Python version of harmonic_potential.cpp; it prints the same. Needs bitsim built with the
finite elements, ENABLE_FEM=ON, the default.

Usage: python harmonic_potential.py
"""

import math

from bitsim.planning import HarmonicPotential, PotentialField, theta_star_mesh
from bitsim.worlds import BoxWorld
from bitsim.printing import print_title

Box = BoxWorld.Box
Obstacles = HarmonicPotential.Obstacles
Status = HarmonicPotential.Status

ROOT = 1.0    # the side of the root elements of the mesh [m]
FINE = 0.125  # the finest elements [m]

# The worlds of the potential_field example: an open room, a cup whose mouth faces the start,
# and the warehouse
ROOM = BoxWorld(8.0, 5.0, [Box(2.0, 2.2, 3.0, 3.2), Box(4.2, 0.6, 5.0, 1.8),
                           Box(5.0, 3.2, 5.8, 4.4)], 0.25, (0.7, 0.7), (7.2, 3.2))
CUP = BoxWorld(8.0, 5.0, [Box(4.0, 1.0, 4.3, 4.0),   # the bottom of the cup
                          Box(3.0, 1.0, 4.0, 1.3),   # its lower side
                          Box(3.0, 3.7, 4.0, 4.0)],  # its upper side
               0.25, (0.7, 2.5), (7.3, 2.5))
WAREHOUSE = BoxWorld.warehouse()

HARMONIC_STATUS = {Status.REACHED: "reached", Status.STUCK: "stuck",
                   Status.MAX_STEPS: "out of steps", Status.NOT_FREE: "start not free"}
FIELD_STATUS = {PotentialField.Status.REACHED: "reached",
                PotentialField.Status.LOCAL_MINIMUM: "local minimum",
                PotentialField.Status.MAX_STEPS: "out of steps"}


def draw(world, adaptive, potential, path):
    """The world from above, a character 20 cm square: # an obstacle, the potential in tenths, 9
    for 0.9 to 1, where the robot's centre can be, * the path, S and G the start and the goal"""
    cols, rows, size = 40, 25, 0.2
    picture = [[" "] * cols for _ in range(rows)]
    for r in range(rows):
        for c in range(cols):
            p = ((c + 0.5) * size, (r + 0.5) * size)
            if not world.is_free(p, 1.0e-9):  # inside a box: no radius at all is free everywhere
                picture[r][c] = "#"
            elif adaptive.is_free(p):
                picture[r][c] = str(min(9, int(potential.value(p) * 10.0)))

    def mark(p, ch):
        c, r = int(p[0] / size), int(p[1] / size)
        if 0 <= c < cols and 0 <= r < rows:
            picture[r][c] = ch

    # every 5 cm along the path
    for a, b in zip(path, path[1:]):
        n = 1 + int(math.hypot(b[0] - a[0], b[1] - a[1]) / 0.05)
        for k in range(n + 1):
            t = k / n
            mark((a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])), "*")
    mark(world.start, "S")
    mark(world.goal, "G")
    for r in range(rows - 1, -1, -1):
        print("  |" + "".join(picture[r]) + "|")


def compare(name, world, rho_0):
    adaptive = world.adaptive_map(ROOT, FINE)
    parameters = PotentialField.Parameters()
    parameters.rho_0 = rho_0
    c = PotentialField(world, parameters).plan()
    held = HarmonicPotential(adaptive, world.start, world.goal, Obstacles.HELD).plan()
    insulated = HarmonicPotential(adaptive, world.start, world.goal).plan()
    a_star = theta_star_mesh(adaptive, world.start, world.goal)

    def row(planner, result, length, steps):
        print(f"  {name:<11}{planner:<24}{result:<15}{length:7.2f}{steps:8d}")

    row("potential field", FIELD_STATUS[c.status], PotentialField.length(c.path), c.n_steps)
    row("harmonic, held", HARMONIC_STATUS[held.status], held.length, held.n_steps)
    row("harmonic, insulated", HARMONIC_STATUS[insulated.status], insulated.length,
        insulated.n_steps)
    row("Theta* on the mesh", "found" if a_star.found else "no path", a_star.length,
        a_star.n_expanded)


def main():
    warehouse = WAREHOUSE.adaptive_map(ROOT, FINE)

    print_title("1. The potential of the warehouse")
    potential = HarmonicPotential(warehouse, WAREHOUSE.start, WAREHOUSE.goal)
    path = potential.plan()
    print(f"  insulated obstacles, 1 at the start, 0 at the goal, on a mesh of "
          f"{warehouse.mesh.n_elements} elements")
    print(f"  {HARMONIC_STATUS[path.status]} in {path.n_steps} steps, {path.length:.2f} m\n")
    draw(WAREHOUSE, warehouse, potential, path.path)

    print_title("2. The three worlds of the potential_field example")
    print("  world      planner                 result          path [m]  steps")
    compare("room", ROOM, 0.5)
    compare("cup", CUP, 0.25)
    compare("warehouse", WAREHOUSE, 0.1)
    print("  (for Theta*, the elements it expanded)")

    print_title("3. Out of the cup")
    cup = CUP.adaptive_map(ROOT, FINE)
    out = HarmonicPotential(cup, CUP.start, CUP.goal)
    round_ = out.plan()
    print(f"  {HARMONIC_STATUS[round_.status]} in {round_.n_steps} steps, {round_.length:.2f} m\n")
    draw(CUP, cup, out, round_.path)

    print_title("4. From anywhere in the warehouse")
    starts = reached = 0
    longest = 0.0
    x = 0.5
    while x < 8.0:
        y = 0.5
        while y < 5.0:
            if warehouse.is_free((x, y)):
                starts += 1
                result = HarmonicPotential(warehouse, (x, y), WAREHOUSE.goal).plan()
                if result.status == Status.REACHED:
                    reached += 1
                    longest = max(longest, result.length)
            y += 0.5
        x += 0.5
    print(f"  from the {starts} free points of a 50 cm lattice, {reached} reach the goal; "
          f"the longest path is {longest:.2f} m")

    print_title("5. Why the obstacles are insulated")
    held = HarmonicPotential(warehouse, WAREHOUSE.start, WAREHOUSE.goal, Obstacles.HELD)
    print(f"  held at 1, the potential at the start differs from 1 by "
          f"{abs(1.0 - held.value(WAREHOUSE.start)):.1e},")
    print(f"  the rounding of a double, and has no gradient: {HARMONIC_STATUS[held.plan().status]}")
    print(f"  insulated, it falls steadily: {potential.value((2.6, 3.4)):.3f} before the door, "
          f"{potential.value((4.6, 3.4)):.3f} after it")


if __name__ == "__main__":
    main()
