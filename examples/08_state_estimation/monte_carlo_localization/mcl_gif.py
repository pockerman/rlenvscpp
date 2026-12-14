"""Make the GIF of monte_carlo_localization from the frames it writes.

mcl_map.csv has the floor, then the obstacles, a box a row: x0,y0,x1,y1. mcl_path.csv has a
row per scan: frame,t,x,y,yaw,est_x,est_y,est_yaw,spread, the true pose,
the filter's estimate and the 1-sigma radius of its particles. mcl_particles.csv has a sample of
the particles of every frame: frame,x,y,yaw. The GIF shows the warehouse from above, the particles
in grey, the robot in green and the estimate in blue, once the particles are close enough
together for it to mean anything. The first frames, while the belief has many peaks, are held
longer.

Usage: python mcl_gif.py [--out monte_carlo_localization.gif] [--frames 120]

Needs imageio and Pillow.
"""
import argparse
import csv
import math
from collections import defaultdict

import imageio.v2 as imageio
import numpy as np
from PIL import Image, ImageDraw

SCALE = 80  # pixels per metre
MARGIN = 20
TOP = 50  # room for the caption
SPREAD_SHOWN = 0.5  # [m] the estimate is drawn once the spread is below this


class Map:
    def __init__(self, path):
        boxes = [tuple(float(r[k]) for k in ("x0", "y0", "x1", "y1")) for r in csv.DictReader(open(path))]
        self.width, self.height = boxes[0][2], boxes[0][3]
        self.boxes = boxes[1:]
        self.size = (int(self.width * SCALE) + 2 * MARGIN, int(self.height * SCALE) + 2 * MARGIN + TOP)


MAP = None


def px(x, y):
    return MARGIN + x * SCALE, TOP + MARGIN + (MAP.height - y) * SCALE


def robot(d, x, y, yaw, colour, radius=0.25):
    cx, cy = px(x, y)
    r = radius * SCALE
    d.ellipse([cx - r, cy - r, cx + r, cy + r], outline=colour, width=3)
    hx, hy = px(x + radius * math.cos(yaw), y + radius * math.sin(yaw))
    d.line([(cx, cy), (hx, hy)], fill=colour, width=3)


def draw(row, particles, trail):
    image = Image.new("RGB", MAP.size, "white")
    d = ImageDraw.Draw(image)
    x0, y0 = px(0, MAP.height)
    x1, y1 = px(MAP.width, 0)
    d.rectangle([x0, y0, x1, y1], outline="#333333", width=3)
    for bx0, by0, bx1, by1 in MAP.boxes:
        a = px(bx0, by1)
        b = px(bx1, by0)
        d.rectangle([a, b], fill="#8c6d46")
    if len(trail) > 1:
        d.line([px(x, y) for x, y in trail], fill="#2ca02c", width=2)
    robot(d, float(row["x"]), float(row["y"]), float(row["yaw"]), "#2ca02c")
    spread = float(row["spread"])
    if spread < SPREAD_SHOWN:
        robot(d, float(row["est_x"]), float(row["est_y"]), float(row["est_yaw"]), "#1f77b4", 0.18)
    # a particle is a dot with a tick towards its heading, drawn on top so that the particles
    # under the robot show
    for x, y, yaw in particles:
        cx, cy = px(x, y)
        hx, hy = px(x + 0.12 * math.cos(yaw), y + 0.12 * math.sin(yaw))
        d.line([(cx, cy), (hx, hy)], fill="#777777", width=1)
        d.ellipse([cx - 2, cy - 2, cx + 2, cy + 2], fill="#444444")
    d.text((MARGIN, 10), f"t = {float(row['t']):5.1f} s    spread of the particles = {spread:4.2f} m",
           fill="black")
    d.text((MARGIN, 26), "particles grey, robot green, estimate blue", fill="#555555")
    return np.asarray(image)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--map", default="mcl_map.csv")
    parser.add_argument("--path", default="mcl_path.csv")
    parser.add_argument("--particles", default="mcl_particles.csv")
    parser.add_argument("--out", default="monte_carlo_localization.gif")
    parser.add_argument("--frames", type=int, default=120, help="the scans drawn, from the first")
    args = parser.parse_args()

    global MAP
    MAP = Map(args.map)
    rows = list(csv.DictReader(open(args.path)))[: args.frames]
    clouds = defaultdict(list)
    for r in csv.DictReader(open(args.particles)):
        clouds[int(r["frame"])].append((float(r["x"]), float(r["y"]), float(r["yaw"])))

    frames, durations, trail = [], [], []
    for i, row in enumerate(rows):
        trail.append((float(row["x"]), float(row["y"])))
        frames.append(draw(row, clouds[i], trail))
        # hold the first frames, where the belief has many peaks
        durations.append(1.5 if i < 4 else 0.1)
    imageio.mimsave(args.out, frames, duration=durations, loop=0)
    print(f"{args.out}: {len(frames)} frames")


if __name__ == "__main__":
    main()
