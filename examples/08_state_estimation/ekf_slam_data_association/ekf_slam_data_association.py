"""SLAM when the landmarks have no names.

In ekf_slam every post carried a marker, and the sensor said which post it saw. Here it does not:
a sighting is a range and a bearing, and the filter has to work out which post it is of, or
whether it is one it has not mapped yet. This is data association, and a wrong answer is not
forgotten: it pulls the robot and the map to agree with it.

The robot drives the loop of ekf_slam, with odometry twice as noisy, four times over the same
data, the same true path, the same odometry and the same sightings, and associates them in turn:
  - with the ids, as ekf_slam did: the answer to compare with;
  - by the nearest post in metres: a sighting is of the mapped post closest to where it puts the
    post, if one is within a fixed radius, 20 cm or 50 cm, and otherwise of a new post;
  - by the Mahalanobis distance, EKFSlam.update_unknown(): the nearest post measured against the
    uncertainty of the robot, the post and the sighting, one sighting to a post, and a doubtful
    sighting dropped.
Two pairs of posts stand only 40 cm apart, close enough to be confused once the robot is unsure
where it is.

The Python version of ekf_slam_data_association.cpp; it prints the same. It draws the noise with
bitsim.random, the C++ generators, so that the runs are those of the C++ version.

Usage: python ekf_slam_data_association.py
"""

import math
from collections import Counter, defaultdict
from dataclasses import dataclass, field

from bitsim.estimation import EKFSlam
from bitsim.worlds import BoxWorld
from bitsim.printing import print_title
from bitsim.random import MT19937, NormalDistribution

DT = 0.1  # [s]
SPEED = 0.3  # [m/s]
MAX_TURN = 1.5  # [rad/s]
SENSOR_RANGE = 2.5  # [m]
SIGHT_EVERY = 5  # steps between sightings
ODOMETRY_NOISE = 2.0  # times the noise of ekf_slam's odometry, so the robot is unsure enough for
                      # the posts to be confused

# The posts of ekf_slam, and two more, each 40 cm from one of them, in the far room
POSTS = [(1.0, 0.25), (2.75, 0.25), (0.25, 2.5), (1.25, 2.5), (2.25, 1.0), (2.25, 4.0),
         (1.0, 4.75), (3.25, 4.5), (3.25, 1.5), (3.95, 1.5), (4.75, 0.25), (6.75, 1.75),
         (5.25, 3.5), (7.75, 2.5), (6.25, 4.75), (7.25, 0.4), (4.25, 4.5), (7.75, 2.9),
         (6.65, 4.75)]

ROUTE = [(2.8, 0.6), (2.8, 3.4), (4.5, 3.4), (4.5, 0.8), (7.3, 0.8), (7.3, 4.7), (4.5, 4.7),
         (4.5, 3.4), (2.8, 3.4), (2.4, 4.5), (0.8, 4.5), (0.8, 0.8), (0.5, 0.5)]

IDS, NEAREST_METRES, MAHALANOBIS = range(3)
Kind = EKFSlam.AssociationResult.Kind


@dataclass
class Score:
    """How a run went"""
    n_sightings: int = 0
    n_wrong: int = 0  # matched to a landmark of another post
    n_discarded: int = 0  # not used
    n_landmarks: int = 0  # in the map at the end
    n_duplicates: int = 0  # landmarks made for a post that already had one
    max_error: float = 0.0  # of the robot's position [m]
    final_error: float = 0.0
    map_error: float = 0.0  # mean, of each landmark from the post that made it [m]
    made_by: list = field(default_factory=list)  # the post whose sighting made each landmark
    confused: Counter = field(default_factory=Counter)  # (post seen, post matched) -> times


def wrap_angle(a):
    """The angle in (-pi, pi], as bitsim::maths::wrap_angle"""
    return math.atan2(math.sin(a), math.cos(a))


def sight(world, pose, p, rng):
    """The sightings from the true pose, as (the post it really is of, range, bearing)"""
    range_noise = NormalDistribution(0.0, p.range_noise)
    bearing_noise = NormalDistribution(0.0, p.bearing_noise)
    x, y, yaw = pose
    seen = []
    for i, (px, py) in enumerate(POSTS):
        dx, dy = px - x, py - y
        distance = math.hypot(dx, dy)
        if distance > SENSOR_RANGE:
            continue
        angle = math.atan2(dy, dx)
        if world.ray_cast((x, y), angle, distance).hit:
            continue
        measured = distance + range_noise(rng)
        seen.append((i, measured, wrap_angle(angle - yaw + bearing_noise(rng))))
    return seen


def run(method, radius=0.0):
    world = BoxWorld.warehouse()
    p = EKFSlam.Parameters()
    p.distance_noise *= ODOMETRY_NOISE
    p.turn_noise *= ODOMETRY_NOISE
    p.turn_drift *= ODOMETRY_NOISE
    if method == NEAREST_METRES:
        # the nearest post in metres is taken at its word: no gate of the filter's either
        p.gate = math.inf
    # every method gets the same random draws, so the same data
    rng = MT19937(7)
    unit = NormalDistribution(0.0, 1.0)
    truth = (world.start[0], world.start[1], 0.0)
    slam = EKFSlam(EKFSlam.Pose(*truth), p)
    made_by = defaultdict(int)  # landmark id -> the post whose sighting made it
    score = Score()

    def make(landmark, post):
        if post in made_by.values():
            score.n_duplicates += 1
        made_by[landmark] = post

    step = 0
    for tx, ty in ROUTE:
        while math.hypot(tx - truth[0], ty - truth[1]) > 0.05:
            x, y, yaw = truth
            error = wrap_angle(math.atan2(ty - y, tx - x) - yaw)
            turn = min(max(error, -MAX_TURN * DT), MAX_TURN * DT)
            distance = SPEED * DT * max(0.0, math.cos(error))
            mid = yaw + 0.5 * turn
            truth = (x + distance * math.cos(mid), y + distance * math.sin(mid),
                     wrap_angle(yaw + turn))
            sd = p.distance_noise * math.sqrt(distance)
            st = math.sqrt(p.turn_noise * p.turn_noise * abs(turn) +
                           p.turn_drift * p.turn_drift * distance)
            measured_distance = distance + sd * unit(rng)
            measured_turn = turn + st * unit(rng)
            slam.predict(measured_distance, measured_turn)
            step += 1
            if step % SIGHT_EVERY == 0:
                seen = sight(world, truth, p, rng)
                score.n_sightings += len(seen)
                if method == IDS:
                    observations = []
                    for post, r, b in seen:
                        if not slam.has_landmark(post):
                            make(post, post)
                        observations.append(EKFSlam.Observation(post, r, b))
                    slam.update(observations)
                elif method == NEAREST_METRES:
                    # where each sighting puts its post, and the mapped post nearest to that
                    for post, r, b in seen:
                        at = slam.pose
                        a = at.yaw + b
                        where = (at.x + r * math.cos(a), at.y + r * math.sin(a))
                        best, best_d = 0, math.inf
                        for i in slam.landmark_ids:
                            m = slam.landmark(i)
                            d = math.hypot(m[0] - where[0], m[1] - where[1])
                            if d < best_d:
                                best, best_d = i, d
                        if best_d <= radius:
                            if made_by[best] != post:
                                score.n_wrong += 1
                                score.confused[(post, made_by[best])] += 1
                        else:
                            best = slam.n_landmarks
                            make(best, post)
                        slam.update([EKFSlam.Observation(best, r, b)])
                else:
                    result = slam.update_unknown([EKFSlam.Sighting(r, b) for _, r, b in seen])
                    for (post, _, _), kind, i in zip(seen, result.kinds, result.ids):
                        if kind == Kind.added:
                            make(i, post)
                        elif kind == Kind.matched and made_by[i] != post:
                            score.n_wrong += 1
                            score.confused[(post, made_by[i])] += 1
                    score.n_discarded += result.n_discarded
            at = slam.pose
            score.max_error = max(score.max_error, math.hypot(at.x - truth[0], at.y - truth[1]))

    at = slam.pose
    score.final_error = math.hypot(at.x - truth[0], at.y - truth[1])
    score.n_landmarks = slam.n_landmarks
    for i in slam.landmark_ids:
        m = slam.landmark(i)
        post = POSTS[made_by[i]]
        score.map_error += math.hypot(m[0] - post[0], m[1] - post[1])
        score.made_by.append(made_by[i])
    score.map_error /= max(1, score.n_landmarks)
    if method == IDS:
        score.n_discarded += slam.n_rejected
    return score


def report(name, s):
    print(f"  {name:<22}{s.n_wrong:>7}{s.n_discarded:>11}{s.n_landmarks:>11}{s.n_duplicates:>12}"
          f"{s.max_error:>12.3f}{s.final_error:>11.3f}{s.map_error:>11.3f}")


def times(n):
    """"once", "twice", "3 times\""""
    return "once" if n == 1 else ("twice" if n == 2 else f"{n} times")


def explain(name, s):
    """Which posts a method got wrong: mapped more than once, or taken for another post"""
    print(f"  {name}")
    lines = [f"    post {post} mapped {times(n)}"
             for post, n in sorted(Counter(s.made_by).items()) if n > 1]
    lines += [f"    post {seen} taken for post {matched} {times(n)}"
              for (seen, matched), n in sorted(s.confused.items())]
    print("\n".join(lines) if lines else "    nothing")


def main():
    print_title("1. The same loop, four ways to tell the posts apart")
    ids = run(IDS)
    print(f"  {len(POSTS)} posts, two pairs 40 cm apart; {ids.n_sightings} sightings, each of a "
          f"post within {SENSOR_RANGE:g} m\n")
    print("                          wrong  not used  landmarks  duplicates   max error"
          "  end error  map error")
    print("                                                                       [m]"
          "        [m]        [m]")
    near = run(NEAREST_METRES, 0.2)
    far = run(NEAREST_METRES, 0.5)
    mahalanobis = run(MAHALANOBIS)
    report("ids", ids)
    report("nearest, within 0.2 m", near)
    report("nearest, within 0.5 m", far)
    report("Mahalanobis", mahalanobis)

    print_title("2. What went wrong")
    explain("nearest, within 0.2 m", near)
    explain("nearest, within 0.5 m", far)
    explain("Mahalanobis", mahalanobis)


if __name__ == "__main__":
    main()
