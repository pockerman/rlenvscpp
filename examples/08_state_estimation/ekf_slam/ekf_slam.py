"""Mapping with SLAM: a robot drives through the warehouse knowing nothing of it but its own
odometry.

Posts with markers stand along the walls and shelves, and a sensor gives the range and bearing of
every post it can see within 2.5 m, with its id. EKF-SLAM works out where the robot is and where
the posts are, at once. The robot drives a loop, through the door and back, and the example
compares SLAM with dead reckoning, the odometry alone, and shows the loop closing: when the robot
sees the first posts again, its uncertainty collapses.

The warehouse is bitsim.worlds.BoxWorld.warehouse(); its shelves and walls hide posts from the
sensor, but the robot does not know where they are.

The Python version of ekf_slam.cpp; it prints the same. It draws the noise with bitsim.random,
the C++ generators, so that the run is that of the C++ version.

Usage: python ekf_slam.py
"""

import math

from bitsim.estimation import EKFSlam
from bitsim.worlds import BoxWorld
from bitsim.printing import print_title
from bitsim.random import MT19937, NormalDistribution

DT = 0.1  # [s]
SPEED = 0.3  # [m/s]
MAX_TURN = 1.5  # [rad/s]
SENSOR_RANGE = 2.5  # [m] the posts the sensor sees
SIGHT_EVERY = 5  # steps between sightings: twice a second

# The posts, with markers, along the walls and the shelves; their ids are their indices
POSTS = [(1.0, 0.25), (2.75, 0.25), (0.25, 2.5), (1.25, 2.5), (2.25, 1.0), (2.25, 4.0),
         (1.0, 4.75), (3.25, 4.5), (3.25, 1.5), (3.95, 1.5), (4.75, 0.25), (6.75, 1.75),
         (5.25, 3.5), (7.75, 2.5), (6.25, 4.75), (7.25, 0.4), (4.25, 4.5)]

# The loop the robot drives: around the first shelf, through the door, around the second room
# and back the same way to where it started
ROUTE = [(2.8, 0.6), (2.8, 3.4), (4.5, 3.4), (4.5, 0.8), (7.3, 0.8), (7.3, 4.7), (4.5, 4.7),
         (4.5, 3.4), (2.8, 3.4), (2.4, 4.5), (0.8, 4.5), (0.8, 0.8), (0.5, 0.5)]


def wrap_angle(a):
    """The angle in (-pi, pi], as bitsim::maths::wrap_angle"""
    return math.atan2(math.sin(a), math.cos(a))


def sight(world, pose, p, rng):
    """The sightings from the true pose (x, y, yaw): the posts within reach that no shelf or
    wall hides, with noise on their ranges and bearings"""
    range_noise = NormalDistribution(0.0, p.range_noise)
    bearing_noise = NormalDistribution(0.0, p.bearing_noise)
    x, y, yaw = pose
    sightings = []
    for i, (px, py) in enumerate(POSTS):
        dx, dy = px - x, py - y
        distance = math.hypot(dx, dy)
        if distance > SENSOR_RANGE:
            continue
        angle = math.atan2(dy, dx)
        if world.ray_cast((x, y), angle, distance).hit:
            continue  # a shelf or a wall is in the way
        measured = distance + range_noise(rng)
        sightings.append(EKFSlam.Observation(i, measured,
                                             wrap_angle(angle - yaw + bearing_noise(rng))))
    return sightings


def simulate():
    """The poses at every step, true, by dead reckoning and by SLAM, and the map"""
    world = BoxWorld.warehouse()
    p = EKFSlam.Parameters()
    rng = MT19937(7)
    unit = NormalDistribution(0.0, 1.0)
    truth = (world.start[0], world.start[1], 0.0)
    odometry = truth
    slam = EKFSlam(EKFSlam.Pose(*truth), p)
    run = {"truth": [], "odometry": [], "slam": [], "slam_sigma": [], "n_mapped": [],
           "waypoints": [], "length": 0.0}

    def record():
        run["truth"].append(truth)
        run["odometry"].append(odometry)
        run["slam"].append(tuple(slam.pose))
        P = slam.pose_covariance
        run["slam_sigma"].append(math.sqrt(P[0, 0] + P[1, 1]))
        run["n_mapped"].append(slam.n_landmarks)

    record()
    step = 0
    for tx, ty in ROUTE:
        while math.hypot(tx - truth[0], ty - truth[1]) > 0.05:
            x, y, yaw = truth
            # steer the true robot towards the waypoint, slowing down when it faces away
            error = wrap_angle(math.atan2(ty - y, tx - x) - yaw)
            turn = min(max(error, -MAX_TURN * DT), MAX_TURN * DT)
            distance = SPEED * DT * max(0.0, math.cos(error))
            mid = yaw + 0.5 * turn
            truth = (x + distance * math.cos(mid), y + distance * math.sin(mid),
                     wrap_angle(yaw + turn))
            run["length"] += distance
            # what the odometry says: the true step with noise of the size SLAM expects
            sd = p.distance_noise * math.sqrt(distance)
            st = math.sqrt(p.turn_noise * p.turn_noise * abs(turn) +
                           p.turn_drift * p.turn_drift * distance)
            measured_distance = distance + sd * unit(rng)
            measured_turn = turn + st * unit(rng)
            ox, oy, oyaw = odometry
            omid = oyaw + 0.5 * measured_turn
            odometry = (ox + measured_distance * math.cos(omid),
                        oy + measured_distance * math.sin(omid), wrap_angle(oyaw + measured_turn))
            slam.predict(measured_distance, measured_turn)
            step += 1
            if step % SIGHT_EVERY == 0:
                slam.update(sight(world, truth, p, rng))
            record()
        run["waypoints"].append(len(run["truth"]) - 1)

    run["ids"] = list(slam.landmark_ids)
    run["estimates"] = [slam.landmark(i) for i in run["ids"]]
    run["covariances"] = [slam.landmark_covariance(i) for i in run["ids"]]
    run["n_rejected"] = slam.n_rejected
    return run


def error(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def draw(world, run):
    """The warehouse from above, 0.2 m a character: # a shelf or wall, o a post, x where SLAM
    put it, * the path by SLAM, . the path by dead reckoning, S the start"""
    cell = 0.2
    cols = int(math.floor(world.width / cell + 0.5))
    rows = int(math.floor(world.height / cell + 0.5))
    canvas = [[" "] * cols for _ in range(rows)]

    def put(x, y, ch):
        c, r = int(math.floor(x / cell)), int(math.floor(y / cell))
        if 0 <= c < cols and 0 <= r < rows:
            canvas[r][c] = ch

    for r in range(rows):
        for c in range(cols):
            x, y = (c + 0.5) * cell, (r + 0.5) * cell
            if any(b.x0 <= x <= b.x1 and b.y0 <= y <= b.y1 for b in world.obstacles):
                canvas[r][c] = "#"
    for pose in run["odometry"]:
        put(pose[0], pose[1], ".")
    for pose in run["slam"]:
        put(pose[0], pose[1], "*")
    for post in POSTS:
        put(post[0], post[1], "o")
    for e in run["estimates"]:
        put(e[0], e[1], "x")
    put(run["truth"][0][0], run["truth"][0][1], "S")
    for r in range(rows - 1, -1, -1):
        print("  |" + "".join(canvas[r]) + "|")


def main():
    world = BoxWorld.warehouse()
    run = simulate()

    print_title("1. The loop")
    print(f"  {len(POSTS)} posts, seen within {SENSOR_RANGE:g} m unless a shelf or wall is in the "
          f"way; {run['length']:.1f} m driven in {len(run['truth']) - 1} steps of {DT:.1f} s")

    print_title("2. Dead reckoning against SLAM, waypoint by waypoint")
    print("  waypoint  driven [m]  odometry error [m]  SLAM error [m]  SLAM 1-sigma [m]"
          "  posts mapped")
    truth = run["truth"]
    driven = 0.0
    last = 0
    for w, k in enumerate(run["waypoints"]):
        for i in range(last + 1, k + 1):
            driven += error(truth[i], truth[i - 1])
        last = k
        print(f"{w + 1:>10}{driven:>12.1f}{error(truth[k], run['odometry'][k]):>20.3f}"
              f"{error(truth[k], run['slam'][k]):>16.3f}{run['slam_sigma'][k]:>18.3f}"
              f"{run['n_mapped'][k]:>14}")

    print_title("3. The map: where SLAM put the posts")
    print("  post   true x, y [m]   SLAM x, y [m]   error [m]   1-sigma [m]")
    total = 0.0
    for i, e, C in zip(run["ids"], run["estimates"], run["covariances"]):
        t = POSTS[i]
        err = math.hypot(t[0] - e[0], t[1] - e[1])
        sigma = math.sqrt(C[0, 0] + C[1, 1])
        total += err
        print(f"{i:>6}{t[0]:>9.2f},{t[1]:>5.2f}{e[0]:>10.2f},{e[1]:>5.2f}{err:>12.3f}{sigma:>14.3f}")
    print(f"  mean error {total / len(run['ids']):.3f} m; {run['n_rejected']} sightings turned "
          "away by the gate")

    print_title("4. The warehouse, the posts and the two paths")
    draw(world, run)


if __name__ == "__main__":
    main()
