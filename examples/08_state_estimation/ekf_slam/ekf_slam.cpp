// Mapping with SLAM: a robot drives through the warehouse knowing nothing of it but its own
// odometry. Posts with markers stand along the walls and shelves, and a sensor gives the range and
// bearing of every post it can see within 2.5 m, with its id. EKF-SLAM works out where the robot
// is and where the posts are, at once. The robot drives a loop, through the door and back, and the
// example compares SLAM with dead reckoning, the odometry alone, and shows the loop closing: when
// the robot sees the first posts again, its uncertainty collapses.
//
// The warehouse is bitsim::worlds::BoxWorld::warehouse(); its shelves and walls hide posts from
// the sensor, but the robot does not know where they are.
//
// Usage: ekf_slam

#include "bitsim/estimation/ekf_slam.h"
#include "bitsim/bitsim_types.h"
#include "bitsim/maths/math_utils.h"
#include "bitsim/utils/io/print_utils.h"
#include "bitsim/worlds/box_world.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <random>
#include <string>
#include <vector>

namespace ekf_slam
{

using bitsim::real_t;
using bitsim::uint_t;
using bitsim::estimation::EKFSlam;
using bitsim::maths::wrap_angle;
using bitsim::worlds::BoxWorld;

const real_t DT = 0.1;           // [s]
const real_t SPEED = 0.3;        // [m/s]
const real_t MAX_TURN = 1.5;     // [rad/s]
const real_t SENSOR_RANGE = 2.5; // [m] the posts the sensor sees
const uint_t SIGHT_EVERY = 5;    // steps between sightings: twice a second

using Point = std::array<real_t, 2>;

// The posts, with markers, along the walls and the shelves; their ids are their indices
const std::vector<Point> POSTS{{1.0, 0.25},  {2.75, 0.25}, {0.25, 2.5}, {1.25, 2.5}, {2.25, 1.0},
                               {2.25, 4.0},  {1.0, 4.75},  {3.25, 4.5}, {3.25, 1.5}, {3.95, 1.5},
                               {4.75, 0.25}, {6.75, 1.75}, {5.25, 3.5}, {7.75, 2.5}, {6.25, 4.75},
                               {7.25, 0.4},  {4.25, 4.5}};

// The loop the robot drives: around the first shelf, through the door, around the second room
// and back the same way to where it started
const std::vector<Point> ROUTE{{2.8, 0.6}, {2.8, 3.4}, {4.5, 3.4}, {4.5, 0.8}, {7.3, 0.8},
                               {7.3, 4.7}, {4.5, 4.7}, {4.5, 3.4}, {2.8, 3.4}, {2.4, 4.5},
                               {0.8, 4.5}, {0.8, 0.8}, {0.5, 0.5}};

using Pose = EKFSlam::Pose;

// What a run gives: the poses at every step, true, by dead reckoning and by SLAM, and the map
struct Run
{
    std::vector<Pose> truth;
    std::vector<Pose> odometry;
    std::vector<Pose> slam;
    std::vector<real_t> slam_sigma;                 // the 1-sigma radius of SLAM's position [m]
    std::vector<uint_t> n_mapped;                   // landmarks in the map
    std::vector<std::size_t> waypoints;             // the step at which each waypoint was reached
    std::vector<uint_t> ids;                        // the landmarks mapped, in order
    std::vector<Point> estimates;                   // where SLAM put them
    std::vector<std::array<real_t, 3>> covariances; // their (xx, xy, yy)
    uint_t n_rejected{0};
    real_t length{0.0}; // [m] driven
};

// The sightings from the true pose: the posts within reach that no shelf or wall hides, with
// noise on their ranges and bearings
std::vector<EKFSlam::Observation> sight(const BoxWorld &world, const Pose &pose,
                                        const EKFSlam::Parameters &p, std::mt19937 &rng)
{
    std::normal_distribution<real_t> range_noise(0.0, p.range_noise);
    std::normal_distribution<real_t> bearing_noise(0.0, p.bearing_noise);
    std::vector<EKFSlam::Observation> sightings;
    for (uint_t id = 0; id < POSTS.size(); ++id)
    {
        const real_t dx = POSTS[id][0] - pose.x;
        const real_t dy = POSTS[id][1] - pose.y;
        const real_t range = std::hypot(dx, dy);
        if (range > SENSOR_RANGE)
        {
            continue;
        }
        const real_t angle = std::atan2(dy, dx);
        if (world.ray_cast({pose.x, pose.y}, angle, range).hit)
        {
            continue; // a shelf or a wall is in the way
        }
        sightings.push_back(
            {id, range + range_noise(rng), wrap_angle(angle - pose.yaw + bearing_noise(rng))});
    }
    return sightings;
}

Run simulate()
{
    const BoxWorld world = BoxWorld::warehouse();
    const EKFSlam::Parameters p{};
    std::mt19937 rng(7);
    std::normal_distribution<real_t> unit(0.0, 1.0);

    Pose truth{world.start()[0], world.start()[1], 0.0};
    Pose odometry = truth;
    EKFSlam slam(truth, p);

    Run run;
    const auto record = [&]()
    {
        run.truth.push_back(truth);
        run.odometry.push_back(odometry);
        run.slam.push_back(slam.pose());
        const auto P = slam.pose_covariance();
        run.slam_sigma.push_back(std::sqrt(P(0, 0) + P(1, 1)));
        run.n_mapped.push_back(slam.n_landmarks());
    };
    record();

    std::size_t step = 0;
    for (const auto &target : ROUTE)
    {
        while (std::hypot(target[0] - truth.x, target[1] - truth.y) > 0.05)
        {
            // steer the true robot towards the waypoint, slowing down when it faces away
            const real_t error =
                wrap_angle(std::atan2(target[1] - truth.y, target[0] - truth.x) - truth.yaw);
            const real_t turn = std::clamp(error, -MAX_TURN * DT, MAX_TURN * DT);
            const real_t distance = SPEED * DT * std::max(0.0, std::cos(error));

            const real_t mid = truth.yaw + 0.5 * turn;
            truth.x += distance * std::cos(mid);
            truth.y += distance * std::sin(mid);
            truth.yaw = wrap_angle(truth.yaw + turn);
            run.length += distance;

            // what the odometry says: the true step with noise of the size SLAM expects
            const real_t sd = p.distance_noise * std::sqrt(distance);
            const real_t st = std::sqrt(p.turn_noise * p.turn_noise * std::abs(turn) +
                                        p.turn_drift * p.turn_drift * distance);
            const real_t measured_distance = distance + sd * unit(rng);
            const real_t measured_turn = turn + st * unit(rng);

            const real_t omid = odometry.yaw + 0.5 * measured_turn;
            odometry.x += measured_distance * std::cos(omid);
            odometry.y += measured_distance * std::sin(omid);
            odometry.yaw = wrap_angle(odometry.yaw + measured_turn);

            slam.predict(measured_distance, measured_turn);
            if (++step % SIGHT_EVERY == 0)
            {
                slam.update(sight(world, truth, p, rng));
            }
            record();
        }
        run.waypoints.push_back(run.truth.size() - 1);
    }

    for (const auto id : slam.landmark_ids())
    {
        run.ids.push_back(id);
        run.estimates.push_back(slam.landmark(id));
        const auto C = slam.landmark_covariance(id);
        run.covariances.push_back({C(0, 0), C(0, 1), C(1, 1)});
    }
    run.n_rejected = slam.n_rejected();
    return run;
}

real_t error(const Pose &a, const Pose &b) { return std::hypot(a.x - b.x, a.y - b.y); }

// The warehouse from above, 0.2 m a character: # a shelf or wall, o a post, x where SLAM put it,
// * the path by SLAM, . the path by dead reckoning, S the start
void draw(const BoxWorld &world, const Run &run)
{
    const real_t cell = 0.2;
    const int cols = static_cast<int>(std::lround(world.width() / cell));
    const int rows = static_cast<int>(std::lround(world.height() / cell));
    std::vector<std::string> canvas(rows, std::string(cols, ' '));
    const auto put = [&](real_t x, real_t y, char ch)
    {
        const int c = static_cast<int>(std::floor(x / cell));
        const int r = static_cast<int>(std::floor(y / cell));
        if (c >= 0 && c < cols && r >= 0 && r < rows)
        {
            canvas[r][c] = ch;
        }
    };
    for (int r = 0; r < rows; ++r)
    {
        for (int c = 0; c < cols; ++c)
        {
            for (const auto &b : world.obstacles())
            {
                const real_t x = (c + 0.5) * cell;
                const real_t y = (r + 0.5) * cell;
                if (x >= b.x0 && x <= b.x1 && y >= b.y0 && y <= b.y1)
                {
                    canvas[r][c] = '#';
                }
            }
        }
    }
    for (const auto &pose : run.odometry)
    {
        put(pose.x, pose.y, '.');
    }
    for (const auto &pose : run.slam)
    {
        put(pose.x, pose.y, '*');
    }
    for (const auto &post : POSTS)
    {
        put(post[0], post[1], 'o');
    }
    for (const auto &e : run.estimates)
    {
        put(e[0], e[1], 'x');
    }
    put(run.truth.front().x, run.truth.front().y, 'S');
    for (int r = rows - 1; r >= 0; --r)
    {
        std::cout << "  |" << canvas[r] << "|\n";
    }
}

void run()
{
    const BoxWorld world = BoxWorld::warehouse();
    const Run run = simulate();

    bitsim::utils::io::print_title("1. The loop");
    std::cout << "  " << POSTS.size() << " posts, seen within " << SENSOR_RANGE
              << " m unless a shelf or wall is in the way; " << std::fixed << std::setprecision(1)
              << run.length << " m driven in " << run.truth.size() - 1 << " steps of " << DT
              << " s\n";

    bitsim::utils::io::print_title("2. Dead reckoning against SLAM, waypoint by waypoint");
    std::cout << "  waypoint  driven [m]  odometry error [m]  SLAM error [m]  SLAM 1-sigma [m]"
                 "  posts mapped\n";
    real_t driven = 0.0;
    std::size_t last = 0;
    for (std::size_t w = 0; w < run.waypoints.size(); ++w)
    {
        const std::size_t k = run.waypoints[w];
        for (std::size_t i = last + 1; i <= k; ++i)
        {
            driven += error(run.truth[i], run.truth[i - 1]);
        }
        last = k;
        std::cout << std::setw(10) << w + 1 << std::setprecision(1) << std::setw(12) << driven
                  << std::setprecision(3) << std::setw(20) << error(run.truth[k], run.odometry[k])
                  << std::setw(16) << error(run.truth[k], run.slam[k]) << std::setw(18)
                  << run.slam_sigma[k] << std::setw(14) << run.n_mapped[k] << "\n";
    }

    bitsim::utils::io::print_title("3. The map: where SLAM put the posts");
    std::cout << "  post   true x, y [m]   SLAM x, y [m]   error [m]   1-sigma [m]\n";
    real_t sum = 0.0;
    for (std::size_t i = 0; i < run.ids.size(); ++i)
    {
        const auto &t = POSTS[run.ids[i]];
        const auto &e = run.estimates[i];
        const real_t err = std::hypot(t[0] - e[0], t[1] - e[1]);
        const real_t sigma = std::sqrt(run.covariances[i][0] + run.covariances[i][2]);
        sum += err;
        std::cout << std::setw(6) << run.ids[i] << std::setprecision(2) << std::setw(9) << t[0]
                  << "," << std::setw(5) << t[1] << std::setw(10) << e[0] << "," << std::setw(5)
                  << e[1] << std::setprecision(3) << std::setw(12) << err << std::setw(14) << sigma
                  << "\n";
    }
    std::cout << "  mean error " << sum / run.ids.size() << " m; " << run.n_rejected
              << " sightings turned away by the gate\n";

    bitsim::utils::io::print_title("4. The warehouse, the posts and the two paths");
    draw(world, run);
}

} // namespace ekf_slam

int main()
{
    ekf_slam::run();
    return 0;
}
