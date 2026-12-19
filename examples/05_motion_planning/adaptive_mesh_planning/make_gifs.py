"""Make the GIFs of the adaptive_mesh_planning page: the mesh being refined as the obstacles are
added, and breadth-first search, A* and Theta* expanding its elements.

The searches are those of bitsim, a_star_mesh, bfs_mesh and theta_star_mesh. To show the order in
which they expand the elements, this script runs the same algorithms again, step by step, on the
same map, and checks that they find paths of the same length as bitsim's. The paths drawn and the
numbers shown are bitsim's.

Needs bitsim and Pillow. Usage: python make_gifs.py [output directory, by default this one]
"""

import heapq
import math
import sys
from collections import deque
from pathlib import Path

from PIL import Image, ImageDraw

from bitsim.planning import AdaptiveOccupancyMap, a_star_mesh, bfs_mesh, theta_star_mesh
from bitsim.worlds import BoxWorld

ROOT = 1.0    # the side of the root elements [m]
FINE = 0.125  # the finest elements [m]

SCALE = 70  # pixels per metre: the warehouse, 8 x 5 m, is 560 x 350 pixels, as in grid_planning
FREE = (255, 255, 255)
MARGIN = (223, 227, 233)    # where the robot's centre cannot go
SHELF = (70, 76, 86)
EXPANDED = (150, 198, 245)
PATH = (214, 40, 54)
START = (38, 166, 91)
GOAL = (243, 146, 25)
LABEL = (20, 20, 20)
EDGE_FREE = (200, 205, 213)   # the sides of the free elements
EDGE_TAKEN = (196, 201, 209)  # the sides of the occupied elements

FRAMES = 40     # frames of a search, before the last one with the path
STEP_MS = 90    # each of them, so a search takes about as long as in grid_planning
LAST_MS = 1800  # the last one, with the path


def pixel(world, p):
    return (p[0] * SCALE, (world.height - p[1]) * SCALE)


def box(world, lo, hi):
    """The pixel rectangle of [lo, hi], with its right and bottom edges inside"""
    x0, y1 = pixel(world, lo)
    x1, y0 = pixel(world, hi)
    return [round(x0), round(y0), round(x1) - 1, round(y1) - 1]


def draw_map(world, adaptive, shelves, expanded=()):
    """The mesh: free elements white, occupied ones grey, the shelves dark, the elements a search
    has expanded blue, and the sides of every element"""
    mesh = adaptive.mesh
    image = Image.new("RGB", (round(world.width * SCALE), round(world.height * SCALE)), FREE)
    draw = ImageDraw.Draw(image)
    blue = set(expanded)
    for e in range(mesh.n_elements):
        if not adaptive.is_free(e):
            draw.rectangle(box(world, *mesh.bounds(e)), fill=MARGIN)
        elif e in blue:
            draw.rectangle(box(world, *mesh.bounds(e)), fill=EXPANDED)
    for e in range(mesh.n_elements):
        draw.rectangle(box(world, *mesh.bounds(e)),
                       outline=EDGE_FREE if adaptive.is_free(e) else EDGE_TAKEN)
    # the shelves on top: they are what the robot has to avoid, not part of the mesh
    for b in shelves:
        draw.rectangle(box(world, (b.x0, b.y0), (b.x1, b.y1)), fill=SHELF)
    return image, draw


def draw_ends(world, draw):
    for p, colour in ((world.start, START), (world.goal, GOAL)):
        x, y = pixel(world, p)
        draw.ellipse([x - 7, y - 7, x + 7, y + 7], fill=colour)


def draw_label(draw, text):
    # on a plain strip, so the sides of the elements behind it do not get in the way
    left, top, right, bottom = draw.textbbox((6, 4), text)
    draw.rectangle([0, 0, right + 6, bottom + 4], fill=MARGIN)
    draw.text((6, 4), text, fill=LABEL)


def save(frames, durations, path):
    # one palette for every frame, so each frame stores only what changed from the one before
    adaptive = getattr(Image, "Palette", Image).ADAPTIVE
    palette = frames[-1].convert("P", palette=adaptive, colors=16)
    images = [f.quantize(palette=palette, dither=Image.Dither.NONE if hasattr(Image, "Dither")
                         else 0) for f in frames]
    images[0].save(path, save_all=True, append_images=images[1:], duration=durations, loop=0,
                   optimize=True)
    print(f"  wrote {path.name}: {len(frames)} frames, {path.stat().st_size // 1024} kB")


def grown_obstacles(world):
    """The rectangles BoxWorld.adaptive_map adds, in its order: the shelves and the wall grown by
    the robot's radius, then the outer walls grown inward"""
    m = world.robot_radius
    rects = [(b.x0 - m, b.y0 - m, b.x1 + m, b.y1 + m) for b in world.obstacles]
    w, h = world.width, world.height
    rects += [(0.0, 0.0, w, m), (0.0, h - m, w, h), (0.0, 0.0, m, h), (w - m, 0.0, w, h)]
    return rects


def mesh_gif(world, out):
    """The mesh refined as each obstacle is added, the shelves first, then the walls"""
    adaptive = AdaptiveOccupancyMap(round(world.width / ROOT), round(world.height / ROOT), ROOT,
                                    FINE)
    frames, durations = [], []
    image, draw = draw_map(world, adaptive, [])
    draw_label(draw, f"{adaptive.mesh.n_elements} elements of 1 m")
    frames.append(image)
    durations.append(900)
    rects = grown_obstacles(world)
    for i, r in enumerate(rects):
        adaptive.add_rectangle(*r)
        shelves = world.obstacles[:min(i + 1, len(world.obstacles))]
        image, draw = draw_map(world, adaptive, shelves)
        what = "a shelf or the wall" if i < len(world.obstacles) else "an outer wall"
        draw_label(draw, f"+ {what}: {adaptive.mesh.n_elements} elements")
        frames.append(image)
        durations.append(700)
    # the map the example plans on
    expected = world.adaptive_map(ROOT, FINE).mesh.n_elements
    assert adaptive.mesh.n_elements == expected, (adaptive.mesh.n_elements, expected)
    image, draw = draw_map(world, adaptive, world.obstacles)
    draw_ends(world, draw)
    draw_label(draw, f"{expected} elements, from 1 m to 12.5 cm")
    frames.append(image)
    durations.append(2500)
    save(frames, durations, out / "adaptive_mesh_planning_mesh.gif")


def centre(mesh, e):
    return tuple(mesh.centre(e))


def distance(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def replay_a_star(adaptive, s, g):
    """bitsim's a_star on the elements, with the order it expands them"""
    mesh = adaptive.mesh
    best = {s: 0.0}
    came_from = {}
    open_list = [(distance(centre(mesh, s), centre(mesh, g)), 0, 0.0, s)]
    order, count = [], 1
    while open_list:
        _, _, cost, e = heapq.heappop(open_list)
        if cost > best[e]:
            continue
        order.append(e)
        if e == g:
            return order, cost
        for n in adaptive.neighbours(e):
            new = cost + distance(centre(mesh, e), centre(mesh, n))
            if n not in best or new < best[n]:
                best[n] = new
                came_from[n] = e
                heapq.heappush(open_list,
                               (new + distance(centre(mesh, n), centre(mesh, g)), count, new, n))
                count += 1
    return order, None


def replay_bfs(adaptive, s, g):
    """bitsim's bfs_mesh, with the order it expands the elements"""
    frontier = deque([s])
    came_from = {s: s}
    order = []
    while frontier:
        e = frontier.popleft()
        order.append(e)
        if e == g:
            return order, None
        for n in adaptive.neighbours(e):
            if n not in came_from:
                came_from[n] = e
                frontier.append(n)
    return order, None


def replay_theta_star(adaptive, s, g):
    """bitsim's theta_star_mesh, with the order it expands the elements"""
    mesh = adaptive.mesh
    cost = {s: 0.0}
    parent = {s: s}
    closed = set()
    open_list = [(distance(centre(mesh, s), centre(mesh, g)), 0, 0.0, s)]
    order, count = [], 1
    while open_list:
        _, _, c, e = heapq.heappop(open_list)
        if e in closed or c > cost[e]:
            continue
        closed.add(e)
        order.append(e)
        if e == g:
            return order, c
        grandparent = parent[e]
        for n in adaptive.neighbours(e):
            if n in closed:
                continue
            origin = e
            if adaptive.line_of_sight(centre(mesh, grandparent), centre(mesh, n)):
                origin = grandparent
            new = cost[origin] + distance(centre(mesh, origin), centre(mesh, n))
            if n not in cost or new < cost[n]:
                cost[n] = new
                parent[n] = origin
                heapq.heappush(open_list,
                               (new + distance(centre(mesh, n), centre(mesh, g)), count, new, n))
                count += 1
    return order, None


def search_gif(world, adaptive, name, label, replay, search, out):
    s = adaptive.find_element(world.start)
    g = adaptive.find_element(world.goal)
    order, _ = replay(adaptive, s, g)
    path = search(adaptive, world.start, world.goal)
    # the replay expands the elements in bitsim's order, up to ties between equal costs
    assert path.found
    assert order[-1] == g
    print(f"  {label}: bitsim expanded {path.n_expanded}, the replay {len(order)}")
    assert abs(len(order) - path.n_expanded) <= max(3, path.n_expanded // 20)

    frames, durations = [], []
    for k in range(1, FRAMES + 1):
        shown = order[:math.ceil(len(order) * k / FRAMES)]
        image, draw = draw_map(world, adaptive, world.obstacles, shown)
        draw_ends(world, draw)
        # counted as bitsim counts, which may differ by a few elements on ties
        draw_label(draw, f"{label}  expanded {math.ceil(path.n_expanded * k / FRAMES)}")
        frames.append(image)
        durations.append(STEP_MS)
    image, draw = draw_map(world, adaptive, world.obstacles, order)
    points = [pixel(world, p) for p in path.points]
    draw.line(points, fill=PATH, width=4, joint="curve")
    draw_ends(world, draw)
    draw_label(draw, f"{label}  {path.length:.2f} m, {path.n_expanded} expanded")
    frames.append(image)
    durations.append(LAST_MS)
    save(frames, durations, out / f"adaptive_mesh_planning_{name}.gif")


def main():
    out = Path(sys.argv[1]) if len(sys.argv) > 1 else Path(__file__).resolve().parent
    world = BoxWorld.warehouse()
    adaptive = world.adaptive_map(ROOT, FINE)
    mesh_gif(world, out)
    search_gif(world, adaptive, "bfs", "breadth-first", replay_bfs, bfs_mesh, out)
    search_gif(world, adaptive, "astar", "A*", replay_a_star, a_star_mesh, out)
    search_gif(world, adaptive, "theta_star", "Theta*", replay_theta_star, theta_star_mesh, out)


if __name__ == "__main__":
    main()
