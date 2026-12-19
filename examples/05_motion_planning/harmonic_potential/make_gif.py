"""Make the GIF of the harmonic_potential page: in the cup of the potential_field example, the
potential field rolls into the cup and stops in a local minimum, and the harmonic potential, shaded
with its isolines, leads round the cup to the goal.

The paths are bitsim's: PotentialField.plan() and HarmonicPotential.plan(). Needs bitsim, built
with the finite elements, and Pillow. Usage: python make_gif.py [output directory, by default this
one]
"""

import math
import sys
from pathlib import Path

from PIL import Image, ImageDraw

from bitsim.planning import HarmonicPotential, PotentialField
from bitsim.worlds import BoxWorld

ROOT = 1.0    # the side of the root elements [m]
FINE = 0.125  # the finest elements [m]

# The cup of the potential_field example: its mouth faces the start
Box = BoxWorld.Box
CUP = BoxWorld(8.0, 5.0, [Box(4.0, 1.0, 4.3, 4.0),   # the bottom of the cup
                          Box(3.0, 1.0, 4.0, 1.3),   # its lower side
                          Box(3.0, 3.7, 4.0, 4.0)],  # its upper side
               0.25, (0.7, 2.5), (7.3, 2.5))

# As in the GIFs of grid_planning and adaptive_mesh_planning
SCALE = 70  # pixels per metre
FREE = (255, 255, 255)
MARGIN = (223, 227, 233)
SHELF = (70, 76, 86)
LOW = (234, 243, 252)    # the potential at 0, the goal
HIGH = (78, 141, 214)    # the potential at 1, the start
ISOLINE = (46, 88, 145)
FIELD_PATH = (138, 64, 190)  # the potential field's path
PATH = (214, 40, 54)         # the harmonic potential's
START = (38, 166, 91)
GOAL = (243, 146, 25)
LABEL = (20, 20, 20)


def pixel(p):
    return (p[0] * SCALE, (CUP.height - p[1]) * SCALE)


def centre_of(x, y):
    """The point at the centre of a pixel"""
    return ((x + 0.5) / SCALE, CUP.height - (y + 0.5) / SCALE)


def floor_image(adaptive, potential=None):
    """The floor: white, or shaded by the potential with an isoline every 0.1; grey where the
    robot's centre cannot be, and the cup dark"""
    w, h = round(CUP.width * SCALE), round(CUP.height * SCALE)
    image = Image.new("RGB", (w, h), FREE)
    pixels = image.load()
    level = {}
    for y in range(h):
        for x in range(w):
            p = centre_of(x, y)
            # inside a box: free with no radius at all is free everywhere, so a tiny one
            if not CUP.is_free(p, 1.0e-9):
                pixels[x, y] = SHELF
            elif not adaptive.is_free(p):
                pixels[x, y] = MARGIN
            elif potential is not None:
                u = min(max(potential.value(p), 0.0), 1.0)
                pixels[x, y] = tuple(round(a + (b - a) * u) for a, b in zip(LOW, HIGH))
                level[x, y] = math.floor(u * 10.0)
    # an isoline where the tenth changes from a pixel to the next
    for (x, y), k in level.items():
        if any(level.get(n, k) != k for n in ((x + 1, y), (x, y + 1))):
            pixels[x, y] = ISOLINE
    return image


def draw_ends(draw):
    for p, colour in ((CUP.start, START), (CUP.goal, GOAL)):
        x, y = pixel(p)
        draw.ellipse([x - 7, y - 7, x + 7, y + 7], fill=colour)


def draw_label(draw, text):
    left, top, right, bottom = draw.textbbox((6, 4), text)
    draw.rectangle([0, 0, right + 6, bottom + 4], fill=MARGIN)
    draw.text((6, 4), text, fill=LABEL)


def draw_path(draw, path, colour):
    if len(path) > 1:
        draw.line([pixel(p) for p in path], fill=colour, width=4, joint="curve")


def draw_minimum(draw, p):
    x, y = pixel(p)
    for d in (-1, 1):
        draw.line([x - 8, y - 8 * d, x + 8, y + 8 * d], fill=FIELD_PATH, width=4)


def frame(floor, label, field=(), harmonic=(), stuck=None):
    image = floor.copy()
    draw = ImageDraw.Draw(image)
    draw_path(draw, list(field), FIELD_PATH)
    if stuck is not None:
        draw_minimum(draw, stuck)
    draw_path(draw, list(harmonic), PATH)
    draw_ends(draw)
    draw_label(draw, label)
    return image


def prefix(path, k, n):
    return path[:max(2, math.ceil(len(path) * k / n))]


def main():
    out = Path(sys.argv[1]) if len(sys.argv) > 1 else Path(__file__).resolve().parent
    adaptive = CUP.adaptive_map(ROOT, FINE)

    parameters = PotentialField.Parameters()
    parameters.rho_0 = 0.25  # as in the potential_field example
    field = PotentialField(CUP, parameters).plan()
    assert field.status == PotentialField.Status.LOCAL_MINIMUM
    potential = HarmonicPotential(adaptive, CUP.start, CUP.goal)
    harmonic = potential.plan()
    assert harmonic.status == HarmonicPotential.Status.REACHED

    plain = floor_image(adaptive)
    shaded = floor_image(adaptive, potential)
    frames, durations = [], []

    # the potential field rolls into the cup
    n = 24
    for k in range(1, n + 1):
        frames.append(frame(plain, "potential field", field=prefix(field.path, k, n)))
        durations.append(70)
    stuck = field.path[-1]
    frames.append(frame(plain, "potential field: stuck in a local minimum", field.path, stuck=stuck))
    durations.append(1600)

    # the harmonic potential, and its path round the cup
    frames.append(frame(shaded, "harmonic potential: no local minima", field.path, stuck=stuck))
    durations.append(1600)
    n = 32
    for k in range(1, n + 1):
        frames.append(frame(shaded, "harmonic potential", field.path,
                            prefix(harmonic.path, k, n), stuck))
        durations.append(70)
    frames.append(frame(shaded, f"harmonic potential: the goal, {harmonic.length:.2f} m",
                        field.path, harmonic.path, stuck))
    durations.append(2600)

    path = out / "harmonic_potential_cup.gif"
    # the palette from the last frame and a swatch of every colour drawn, so the small ones, the
    # start and the goal, keep their colours exactly
    swatches = [FREE, MARGIN, SHELF, LOW, HIGH, ISOLINE, FIELD_PATH, PATH, START, GOAL, LABEL]
    source = Image.new("RGB", (frames[-1].width, frames[-1].height + 40), FREE)
    source.paste(frames[-1], (0, 0))
    draw = ImageDraw.Draw(source)
    for i, colour in enumerate(swatches):
        draw.rectangle([i * 50, frames[-1].height, i * 50 + 49, frames[-1].height + 39],
                       fill=colour)
    palette = source.convert("P", palette=Image.Palette.ADAPTIVE, colors=128)
    images = [f.quantize(palette=palette, dither=Image.Dither.NONE) for f in frames]
    images[0].save(path, save_all=True, append_images=images[1:], duration=durations, loop=0,
                   optimize=True)
    print(f"wrote {path.name}: {len(frames)} frames, {path.stat().st_size // 1024} kB; "
          f"the potential field stopped at ({stuck[0]:.2f}, {stuck[1]:.2f}), "
          f"the harmonic path is {harmonic.length:.2f} m")


if __name__ == "__main__":
    main()
