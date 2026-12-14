\page bitsim_example_monte_carlo_localization Where am I? Monte Carlo localisation with a particle filter

\ref bitsim_example_ekf_slam and the Kalman filters before it all start from a known pose and keep
track of it. A robot switched on somewhere in a building it has a map of does not know where it
is, and it cannot be given a starting guess. That is *global localisation*. The robot here has
odometry and a ring of 12 range beams, and a particle filter starts with particles all over the
free floor of the warehouse, at every heading. As the robot drives, the scans rule out every place
that does not look like where it is.

![The warehouse from above. At first the particles, grey, are everywhere; after one scan they are in a few places that look alike to the robot; for a while two corners remain, the right one and the one at the top left; then only the right one is left, and the estimate, blue, follows the robot, green, round its loop](monte_carlo_localization.gif)

## What you need

Nothing beyond bitsim itself. See \ref bitsim_install. To make the GIF, Python with imageio and
Pillow.

## A belief of particles

A Kalman filter keeps the belief as one Gaussian, a mean and a covariance: one place, with an
uncertainty about it. After the first scan the robot here could be in any of several places, and
no Gaussian can hold that. A particle filter holds the belief as a cloud of samples, the particles,
each a pose the robot might be in, with a weight. Where the particles are thick the robot probably
is. Any belief can be held this way, with enough particles.

\ref bitsim::estimation::ParticleFilter "ParticleFilter" works on any state type: here
`Pose{x, y, yaw}`. Each step has two halves.

- **predict(move)** moves every particle as the odometry says the robot moved, each with noise
  drawn afresh, of the size of the odometry's own. The cloud spreads, as the robot's uncertainty
  grows.
- **update(log_likelihood)** weighs every particle by how well it explains the scan. From each
  particle the map predicts the 12 ranges, and each measured range is compared with its
  prediction. The filter keeps the weights as logarithms, so a likelihood of 12 beams, or of a
  hundred, does not underflow.

When most of the weight sits on a few particles, the rest are wasted. When the effective sample
size \f$1/\sum_i w_i^2\f$ falls below half the number of particles, the filter *resamples*: it
draws a new cloud from the old, by weight, so that particles of large weight are copied and those
of small weight die out. Resampling is systematic, with one random offset and evenly spaced picks,
which is less noisy than drawing at random.

@code{.cpp}
using bitsim::estimation::ParticleFilter;

ParticleFilterConfig config;               // 1000 particles, resample below N/2
config.n_particles = 2000;
ParticleFilter<Pose> pf(config);
pf.initialize(anywhere_on_the_floor);      // Pose(std::mt19937 &)

// every step: move the particles as the odometry says, with noise
pf.predict([&](Pose &p, std::mt19937 &rng) { drive(p, d + noise(rng), turn + noise(rng)); });

// every scan: weigh them by how well they explain it
pf.update([&](const Pose &p) { return log_likelihood(world, p, scan); });
@endcode

## The likelihood of a scan

Each beam is taken as a Gaussian about the range the map predicts, with a small uniform floor for
what the map does not hold, and the beams as independent. A particle inside a shelf cannot be the
robot, and gets a log-likelihood of \f$-\infty\f$.

The Gaussian is 50 cm wide, ten times the sensor's noise. At the start the particles are tens of
centimetres and many degrees apart, and none is exactly where the robot is. A likelihood as narrow
as the noise would weigh a particle by how lucky its placing was, not by how close it is to the
robot.

## Too sure, too soon

A scan rules out most of the floor, but not every place that looks like the robot's: the corner
it starts in looks much like the others. A belief of particles holds all of them only if each
look-alike place has particles near enough to the robot's pose to explain the scan. With few
particles, one place happens to have the best-placed particle, takes the weight, and after
resampling the others are gone. The filter is sure, and may be wrong.

It does not stay wrong for long. A wrong cluster of particles moves as the robot does, and soon
drives into a shelf or a wall, where the warehouse stops looking like what the robot sees. Every one of its particles then has a log-likelihood of \f$-\infty\f$, and
update() returns false: no particle explains the scan. The example starts the filter again from
the prior, particles all over the floor, and it finds the robot from where it now is.

## What happens

With 2000 particles the first scan, half a second in, leaves particles in many places. By 2 s
two clusters are left: the right corner and the one at the top left. After 3 s only
the right one is left, as in the GIF, and from then on the estimate stays within a few centimetres
of the truth, round the whole 28.8 m loop. Dead reckoning from the true start, which the filter
was not told, ends 1.01 m off.

How many particles does it take? 20 runs for each number, from different seeds:

@code
   particles   first localised   in the right place   settled [s]   lost   right at the end
         100             20/20                 1/20          47.3     73              15/20
         300             20/20                 4/20          24.1     39              17/20
        1000             20/20                 9/20          16.4     13              20/20
        3000             20/20                14/20           7.4      5              20/20
       10000             20/20                19/20           3.6      1              20/20
@endcode

*First localised* is when the particles first gathered within 0.2 m of one another, and *in the
right place* is whether that was within 0.3 m of the robot. *Settled* is from when on the estimate
stayed right, over the runs that ended right. *Lost* counts, over all 20 runs, the times no
particle explained a scan and the filter started again.

With few particles the filter is nearly always sure too soon: with 100, its first guess was right
once in 20 runs, and it was lost 73 times. It still ended right in 15 runs, by losing the wrong
guesses until a right one stuck. With 1000 particles it always ends right; with 10000 its first
guess is right in 19 runs of 20, and it settles in under 4 s. Particles cost time, though: each
scan casts 12 beams from every one of them.

## Running the example

@code{.sh}
./monte_carlo_localization [--particles 2000] [--runs 20]
python examples/08_state_estimation/monte_carlo_localization/mcl_gif.py
@endcode

The first writes `mcl_map.csv`, `mcl_path.csv` and `mcl_particles.csv`, from which the second
draws `monte_carlo_localization.gif`. It takes about a minute, most of it the runs with 10000
particles.

## Output

@code
1. One run with 2000 particles, from anywhere on the floor
      t [s]   spread [m]   error [m]   dead reckoning [m]
        0.5         3.61        2.44                 0.02
       10.0         0.06        0.14                 0.11
       20.0         0.03        0.05                 0.19
       30.0         0.03        0.03                 0.17
       40.0         0.05        0.04                 0.32
       50.0         0.06        0.03                 0.41
       60.0         0.07        0.05                 0.46
       70.0         0.04        0.04                 0.38
       80.0         0.05        0.02                 0.35
       90.0         0.05        0.03                 0.62
      100.0         0.07        0.03                 0.99
   localised after 3.0 s, in the right place; drove 28.8 m; lost 0 times
   at the end: error 0.03 m, spread 0.07 m; dead reckoning from the true start 1.01 m off
   the frames are in mcl_map.csv, mcl_path.csv and mcl_particles.csv

2. How many particles it takes: 20 runs each
   particles   first localised   in the right place   settled [s]   lost   right at the end
         100             20/20                 1/20          47.3     73              15/20
         300             20/20                 4/20          24.1     39              17/20
        1000             20/20                 9/20          16.4     13              20/20
        3000             20/20                14/20           7.4      5              20/20
       10000             20/20                19/20           3.6      1              20/20
   first localised: the spread first fell below 0.2 m; right: within 0.3 m of the truth
   settled: from when on it stayed right, over the runs right at the end; lost: the times,
   over all the runs, that no particle explained a scan and the filter started again
@endcode

## Things to try

1. Make the likelihood as narrow as the sensor's noise, `sigma = RANGE_NOISE`, and see what it
   does to the first guesses and to the times the filter is lost.
2. Kidnap the robot: halfway round, move it somewhere else without telling the filter. How long
   until it notices? Adding a few particles from the prior at every scan, *augmented* Monte Carlo
   localisation, finds it sooner.
3. Use 4 beams instead of 12. Which places can the robot no longer tell apart?

## The code

\include monte_carlo_localization.cpp
