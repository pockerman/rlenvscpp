// Monte Carlo localisation: a robot is switched on somewhere in the warehouse, which it has a map
// of, without knowing where. It has odometry and a ring of 12 range beams. A particle filter
// starts with particles all over the free floor, at every heading, and the robot drives its loop:
// the beams rule out every place that does not look like where it is, the belief splits into the
// few places that do, and these die out one by one until one is left. A Kalman filter cannot do
// this: its belief is one Gaussian, one place.
//
// The example drives the loop once with 2000 particles and prints how the belief narrows, then
// asks how many particles it takes, over 20 runs for each number.
//
// Usage: monte_carlo_localization [--particles 2000] [--runs 20]

#include "bitsim/bitsim_types.h"
#include "bitsim/estimation/particle_filter.h"
#include "bitsim/maths/math_utils.h"
#include "bitsim/planning/box_world.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <random>
#include <string>
#include <vector>

namespace monte_carlo_localization
{

using bitsim::real_t;
using bitsim::uint_t;
using bitsim::estimation::ParticleFilter;
using bitsim::estimation::ParticleFilterConfig;
using bitsim::maths::wrap_angle;
using bitsim::planning::BoxWorld;

const real_t PI = 3.14159265358979323846;
const real_t DT = 0.1;           // [s]
const real_t SPEED = 0.3;        // [m/s]
const real_t MAX_TURN = 1.5;     // [rad/s]
const uint_t SCAN_EVERY = 5;     // steps between scans: twice a second
const uint_t N_BEAMS = 12;       // every 30 degrees
const real_t MAX_RANGE = 3.0;    // [m]
const real_t RANGE_NOISE = 0.05; // [m] of a beam
// the odometry's noise: of the distance, per square root of a metre, of the turn, per square
// root of a radian, and the drift of the heading, per square root of a metre
const real_t DISTANCE_NOISE = 0.05;
const real_t TURN_NOISE = 0.05;
const real_t TURN_DRIFT = 0.02;
// the filter's localised once the 1-sigma radius of its particles is below this [m]
const real_t LOCALISED = 0.2;
// and right if its estimate is within this of the truth [m]
const real_t RIGHT = 0.3;

using Point = std::array<real_t, 2>;

struct Pose
{
    real_t x{0.0};
    real_t y{0.0};
    real_t yaw{0.0};
};

// The loop of ekf_slam: around the first shelf, through the door, around the second room and
// back the same way
const std::vector<Point> ROUTE{{2.8, 0.6}, {2.8, 3.4}, {4.5, 3.4}, {4.5, 0.8}, {7.3, 0.8},
                               {7.3, 4.7}, {4.5, 4.7}, {4.5, 3.4}, {2.8, 3.4}, {2.4, 4.5},
                               {0.8, 4.5}, {0.8, 0.8}, {0.5, 0.5}};

// The ranges of the beams from a pose, beam i at i * 30 degrees from the heading
std::array<real_t, N_BEAMS> scan(const BoxWorld &world, const Pose &pose)
{
    std::array<real_t, N_BEAMS> ranges{};
    for (uint_t i = 0; i < N_BEAMS; ++i)
    {
        const real_t angle = pose.yaw + 2.0 * PI * static_cast<real_t>(i) / N_BEAMS;
        ranges[i] = world.ray_cast({pose.x, pose.y}, angle, MAX_RANGE).distance;
    }
    return ranges;
}

// log p(scan | pose), up to a constant. Each beam is a Gaussian about the range the map
// predicts, with a little room for what the map does not hold, and the beams independent. The
// Gaussian is ten times as wide as the sensor's noise: at the start the particles are tens of
// centimetres and many degrees apart, none of them exactly where the robot is, and a likelihood
// as narrow as the noise would bet everything on the luckiest of them. A pose that is not on the
// free floor cannot be the robot's
real_t log_likelihood(const BoxWorld &world, const Pose &pose,
                      const std::array<real_t, N_BEAMS> &measured)
{
    if (!world.is_free({pose.x, pose.y}, 0.5 * world.robot_radius()))
    {
        return -std::numeric_limits<real_t>::infinity();
    }
    const real_t sigma = 10.0 * RANGE_NOISE;
    const real_t norm = 1.0 / (std::sqrt(2.0 * PI) * sigma);
    const real_t floor = 0.02 / MAX_RANGE; // what the map does not hold
    const auto predicted = scan(world, pose);
    real_t sum = 0.0;
    for (uint_t i = 0; i < N_BEAMS; ++i)
    {
        const real_t e = (measured[i] - predicted[i]) / sigma;
        sum += std::log(0.98 * norm * std::exp(-0.5 * e * e) + floor);
    }
    return sum;
}

// A step of the differential drive, the turn split about the move
void drive(Pose &pose, real_t distance, real_t turn)
{
    const real_t mid = pose.yaw + 0.5 * turn;
    pose.x += distance * std::cos(mid);
    pose.y += distance * std::sin(mid);
    pose.yaw = wrap_angle(pose.yaw + turn);
}

// The noise of the odometry over a step of distance and turn: the standard deviations of each
std::array<real_t, 2> odometry_noise(real_t distance, real_t turn)
{
    return {DISTANCE_NOISE * std::sqrt(std::abs(distance)),
            std::sqrt(TURN_NOISE * TURN_NOISE * std::abs(turn) +
                      TURN_DRIFT * TURN_DRIFT * std::abs(distance))};
}

// The weighted mean pose, its heading the direction of the mean of unit vectors, and the 1-sigma
// radius of the particles about it [m]
struct Estimate
{
    Pose pose;
    real_t spread{0.0};
};

Estimate estimate(const ParticleFilter<Pose> &pf)
{
    Estimate e;
    e.pose.x = pf.expectation([](const Pose &p) { return p.x; });
    e.pose.y = pf.expectation([](const Pose &p) { return p.y; });
    const real_t c = pf.expectation([](const Pose &p) { return std::cos(p.yaw); });
    const real_t s = pf.expectation([](const Pose &p) { return std::sin(p.yaw); });
    e.pose.yaw = std::atan2(s, c);
    e.spread = std::sqrt(pf.expectation(
        [&](const Pose &p)
        {
            const real_t dx = p.x - e.pose.x;
            const real_t dy = p.y - e.pose.y;
            return dx * dx + dy * dy;
        }));
    return e;
}

real_t distance(const Pose &a, const Pose &b) { return std::hypot(a.x - b.x, a.y - b.y); }

// What a run gives
struct Run
{
    real_t localised_at{-1.0};   // [s] when the spread first fell below LOCALISED, -1 for never
    bool localised_right{false}; // and whether the estimate was then within 0.3 m of the truth
    real_t settled_at{0.0};      // [s] from when on the estimate stayed within 0.3 m
    real_t final_error{0.0};     // [m] of the estimate at the end
    real_t final_spread{0.0};    // [m]
    real_t dead_reckoning_error{0.0}; // [m] at the end, of odometry from the true start
    real_t length{0.0};               // [m] driven
    uint_t n_restarts{0};             // times the filter was lost and started again
};

// A frame for the GIF: a sample of the particles, and the truth and the estimate
struct Frame
{
    real_t t;
    Pose truth;
    Estimate estimate;
    std::vector<Pose> particles;
};

// A sample of 400 particles. Drawn by weight, so that it is a sample of the belief whether or
// not the filter has just resampled
Frame frame(const ParticleFilter<Pose> &pf, real_t t, const Pose &truth)
{
    Frame f{t, truth, estimate(pf), {}};
    std::mt19937 rng(static_cast<uint_t>(t * 100.0));
    std::discrete_distribution<std::size_t> pick(pf.weights().begin(), pf.weights().end());
    for (int i = 0; i < 400; ++i)
    {
        f.particles.push_back(pf.particles()[pick(rng)]);
    }
    return f;
}

Run simulate(uint_t n_particles, uint_t seed, std::vector<Frame> *frames, bool verbose)
{
    const BoxWorld world = BoxWorld::warehouse();
    std::mt19937 rng(seed);
    std::normal_distribution<real_t> unit(0.0, 1.0);

    ParticleFilterConfig config;
    config.n_particles = n_particles;
    config.seed = seed + 1000;
    ParticleFilter<Pose> pf(config);
    // the prior: anywhere on the free floor, at any heading
    const auto prior = [&](std::mt19937 &r)
    {
        std::uniform_real_distribution<real_t> x(0.0, world.width());
        std::uniform_real_distribution<real_t> y(0.0, world.height());
        std::uniform_real_distribution<real_t> yaw(-PI, PI);
        while (true)
        {
            const Pose p{x(r), y(r), yaw(r)};
            if (world.is_free({p.x, p.y}))
            {
                return p;
            }
        }
    };
    pf.initialize(prior);

    Pose truth{world.start()[0], world.start()[1], 0.0};
    Pose odometry = truth;
    Run run;
    if (frames)
    {
        frames->push_back(frame(pf, 0.0, truth));
    }
    std::size_t step = 0;
    real_t next_report = 0.0;
    if (verbose)
    {
        std::printf("      t [s]   spread [m]   error [m]   dead reckoning [m]\n");
    }
    for (const auto &target : ROUTE)
    {
        while (std::hypot(target[0] - truth.x, target[1] - truth.y) > 0.05)
        {
            // steer the true robot towards the waypoint, slowing down when it faces away
            const real_t error =
                wrap_angle(std::atan2(target[1] - truth.y, target[0] - truth.x) - truth.yaw);
            const real_t turn = std::clamp(error, -MAX_TURN * DT, MAX_TURN * DT);
            const real_t d = SPEED * DT * std::max(0.0, std::cos(error));
            drive(truth, d, turn);
            run.length += d;

            // what the odometry says
            const auto noise = odometry_noise(d, turn);
            const real_t measured_d = d + noise[0] * unit(rng);
            const real_t measured_turn = turn + noise[1] * unit(rng);
            drive(odometry, measured_d, measured_turn);

            // every particle moves as the odometry says, with noise of its own
            pf.predict(
                [&](Pose &p, std::mt19937 &r)
                {
                    std::normal_distribution<real_t> n(0.0, 1.0);
                    const auto sd = odometry_noise(measured_d, measured_turn);
                    drive(p, measured_d + sd[0] * n(r), measured_turn + sd[1] * n(r));
                });

            ++step;
            if (step % SCAN_EVERY == 0)
            {
                auto measured = scan(world, truth);
                for (auto &r : measured)
                {
                    r = std::clamp(r + RANGE_NOISE * unit(rng), 0.0, MAX_RANGE);
                }
                if (!pf.update([&](const Pose &p) { return log_likelihood(world, p, measured); }))
                {
                    // no particle explains the scan: the filter is lost, and starts again
                    pf.initialize(prior);
                    pf.update([&](const Pose &p) { return log_likelihood(world, p, measured); });
                    ++run.n_restarts;
                }

                const auto e = estimate(pf);
                const real_t t = static_cast<real_t>(step) * DT;
                if (distance(e.pose, truth) >= RIGHT)
                {
                    run.settled_at = t + SCAN_EVERY * DT;
                }
                if (run.localised_at < 0.0 && e.spread < LOCALISED)
                {
                    run.localised_at = t;
                    run.localised_right = distance(e.pose, truth) < RIGHT;
                }
                if (frames)
                {
                    frames->push_back(frame(pf, t, truth));
                }
                if (verbose && t + 1e-9 >= next_report)
                {
                    std::printf("   %8.1f   %10.2f   %9.2f   %18.2f\n", t, e.spread,
                                distance(e.pose, truth), distance(odometry, truth));
                    next_report += 10.0;
                }
            }
        }
    }
    const auto e = estimate(pf);
    run.final_error = distance(e.pose, truth);
    run.final_spread = e.spread;
    run.dead_reckoning_error = distance(odometry, truth);
    return run;
}

void write_frames(const BoxWorld &world, const std::vector<Frame> &frames)
{
    std::ofstream map("mcl_map.csv");
    map << "x0,y0,x1,y1\n";
    // the floor, then the obstacles
    map << 0.0 << "," << 0.0 << "," << world.width() << "," << world.height() << "\n";
    for (const auto &b : world.obstacles())
    {
        map << b.x0 << "," << b.y0 << "," << b.x1 << "," << b.y1 << "\n";
    }
    std::ofstream path("mcl_path.csv");
    path << "frame,t,x,y,yaw,est_x,est_y,est_yaw,spread\n";
    std::ofstream particles("mcl_particles.csv");
    particles << "frame,x,y,yaw\n";
    for (std::size_t i = 0; i < frames.size(); ++i)
    {
        const auto &f = frames[i];
        path << i << "," << f.t << "," << f.truth.x << "," << f.truth.y << "," << f.truth.yaw << ","
             << f.estimate.pose.x << "," << f.estimate.pose.y << "," << f.estimate.pose.yaw << ","
             << f.estimate.spread << "\n";
        for (const auto &p : f.particles)
        {
            particles << i << "," << p.x << "," << p.y << "," << p.yaw << "\n";
        }
    }
}

} // namespace monte_carlo_localization

int main(int argc, char **argv)
{
    using namespace monte_carlo_localization;
    uint_t n_particles = 2000;
    uint_t n_runs = 20;
    for (int i = 1; i + 1 < argc; i += 2)
    {
        if (std::string(argv[i]) == "--particles")
        {
            n_particles = std::strtoul(argv[i + 1], nullptr, 10);
        }
        else if (std::string(argv[i]) == "--runs")
        {
            n_runs = std::strtoul(argv[i + 1], nullptr, 10);
        }
    }

    std::printf("1. One run with %lu particles, from anywhere on the floor\n", n_particles);
    std::vector<Frame> frames;
    const auto run = simulate(n_particles, 7, &frames, true);
    std::printf("   localised after %.1f s, %s; drove %.1f m; lost %lu times\n", run.localised_at,
                run.localised_right ? "in the right place" : "in the WRONG place", run.length,
                run.n_restarts);
    std::printf("   at the end: error %.2f m, spread %.2f m; dead reckoning from the true start "
                "%.2f m off\n",
                run.final_error, run.final_spread, run.dead_reckoning_error);
    write_frames(BoxWorld::warehouse(), frames);
    std::printf("   the frames are in mcl_map.csv, mcl_path.csv and mcl_particles.csv\n\n");

    std::printf("2. How many particles it takes: %lu runs each\n", n_runs);
    std::printf(
        "   particles   first localised   in the right place   settled [s]   lost   right at "
        "the end\n");
    for (const uint_t n : {uint_t{100}, uint_t{300}, uint_t{1000}, uint_t{3000}, uint_t{10000}})
    {
        uint_t localised = 0;
        uint_t right = 0;
        uint_t right_at_end = 0;
        real_t settled = 0.0;
        uint_t lost = 0;
        for (uint_t s = 0; s < n_runs; ++s)
        {
            const auto r = simulate(n, 100 + s, nullptr, false);
            localised += r.localised_at >= 0.0 ? 1 : 0;
            right += r.localised_at >= 0.0 && r.localised_right ? 1 : 0;
            lost += r.n_restarts;
            if (r.final_error < RIGHT)
            {
                ++right_at_end;
                settled += r.settled_at;
            }
        }
        std::printf("   %9lu   %12lu/%lu   %15lu/%lu   %11.1f   %4lu   %13lu/%lu\n", n, localised,
                    n_runs, right, n_runs, right_at_end > 0 ? settled / right_at_end : 0.0, lost,
                    right_at_end, n_runs);
    }
    std::printf(
        "   first localised: the spread first fell below %.1f m; right: within %.1f m of the "
        "truth\n"
        "   settled: from when on it stayed right, over the runs right at the end; lost: the "
        "times,\n"
        "   over all the runs, that no particle explained a scan and the filter started "
        "again\n",
        LOCALISED, RIGHT);
    return 0;
}
