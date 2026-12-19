// SLAM when the landmarks have no names. In ekf_slam every post carried a marker, and the sensor
// said which post it saw. Here it does not: a sighting is a range and a bearing, and the filter has
// to work out which post it is of, or whether it is one it has not mapped yet. This is data
// association, and a wrong answer is not forgotten: it pulls the robot and the map to agree with
// it.
//
// The robot drives the loop of ekf_slam, with odometry twice as noisy, four times over the same
// data, the same true path, the same odometry and the same sightings, and associates them in turn:
//   - with the ids, as ekf_slam did: the answer to compare with;
//   - by the nearest post in metres: a sighting is of the mapped post closest to where it puts the
//     post, if one is within a fixed radius, 20 cm or 50 cm, and otherwise of a new post;
//   - by the Mahalanobis distance, EKFSlam::update_unknown(): the nearest post measured against
//     the uncertainty of the robot, the post and the sighting, one sighting to a post, and a
//     doubtful sighting dropped.
// Two pairs of posts stand only 40 cm apart, close enough to be confused once the robot is unsure
// where it is.
//
// Usage: ekf_slam_data_association

#include "bitsim/bitsim_types.h"
#include "bitsim/estimation/ekf_slam.h"
#include "bitsim/maths/math_utils.h"
#include "bitsim/utils/io/print_utils.h"
#include "bitsim/worlds/box_world.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <limits>
#include <map>
#include <random>
#include <string>
#include <vector>

namespace ekf_slam_data_association
{

using bitsim::real_t;
using bitsim::uint_t;
using bitsim::estimation::EKFSlam;
using bitsim::maths::wrap_angle;
using bitsim::worlds::BoxWorld;

const real_t DT = 0.1;             // [s]
const real_t SPEED = 0.3;          // [m/s]
const real_t MAX_TURN = 1.5;       // [rad/s]
const real_t SENSOR_RANGE = 2.5;   // [m]
const uint_t SIGHT_EVERY = 5;      // steps between sightings
const real_t ODOMETRY_NOISE = 2.0; // times the noise of ekf_slam's odometry, so the robot is
                                   // unsure enough for the posts to be confused

using Point = std::array<real_t, 2>;

// The posts of ekf_slam, and two more, each 40 cm from one of them, in the far room
const std::vector<Point> POSTS{{1.0, 0.25},  {2.75, 0.25}, {0.25, 2.5}, {1.25, 2.5}, {2.25, 1.0},
                               {2.25, 4.0},  {1.0, 4.75},  {3.25, 4.5}, {3.25, 1.5}, {3.95, 1.5},
                               {4.75, 0.25}, {6.75, 1.75}, {5.25, 3.5}, {7.75, 2.5}, {6.25, 4.75},
                               {7.25, 0.4},  {4.25, 4.5},  {7.75, 2.9}, {6.65, 4.75}};

const std::vector<Point> ROUTE{{2.8, 0.6}, {2.8, 3.4}, {4.5, 3.4}, {4.5, 0.8}, {7.3, 0.8},
                               {7.3, 4.7}, {4.5, 4.7}, {4.5, 3.4}, {2.8, 3.4}, {2.4, 4.5},
                               {0.8, 4.5}, {0.8, 0.8}, {0.5, 0.5}};

enum class Method
{
    ids,
    nearest_metres,
    mahalanobis
};

using Pose = EKFSlam::Pose;

// How a run went
struct Score
{
    uint_t n_sightings{0};
    uint_t n_wrong{0};      // matched to a landmark of another post
    uint_t n_discarded{0};  // not used
    uint_t n_landmarks{0};  // in the map at the end
    uint_t n_duplicates{0}; // landmarks made for a post that already had one
    real_t max_error{0.0};  // of the robot's position [m]
    real_t final_error{0.0};
    real_t map_error{0.0};        // mean, of each landmark from the post that made it [m]
    std::vector<Point> landmarks; // the map at the end
    std::vector<uint_t> made_by;  // the post whose sighting made each landmark
    std::map<std::pair<uint_t, uint_t>, uint_t> confused; // (post seen, post matched) -> times
};

// A sighting from the true pose, and the post it really is of
struct Seen
{
    uint_t post;
    real_t range;
    real_t bearing;
};

std::vector<Seen> sight(const BoxWorld &world, const Pose &pose, const EKFSlam::Parameters &p,
                        std::mt19937 &rng)
{
    std::normal_distribution<real_t> range_noise(0.0, p.range_noise);
    std::normal_distribution<real_t> bearing_noise(0.0, p.bearing_noise);
    std::vector<Seen> seen;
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
            continue;
        }
        seen.push_back(
            {id, range + range_noise(rng), wrap_angle(angle - pose.yaw + bearing_noise(rng))});
    }
    return seen;
}

Score run(Method method, real_t radius = 0.0)
{
    const BoxWorld world = BoxWorld::warehouse();
    EKFSlam::Parameters p{};
    p.distance_noise *= ODOMETRY_NOISE;
    p.turn_noise *= ODOMETRY_NOISE;
    p.turn_drift *= ODOMETRY_NOISE;
    if (method == Method::nearest_metres)
    {
        // the nearest post in metres is taken at its word: no gate of the filter's either
        p.gate = std::numeric_limits<real_t>::infinity();
    }
    // every method gets the same random draws, so the same data
    std::mt19937 rng(7);
    std::normal_distribution<real_t> unit(0.0, 1.0);

    Pose truth{world.start()[0], world.start()[1], 0.0};
    EKFSlam slam(truth, p);
    std::map<uint_t, uint_t> made_by; // landmark id -> the post whose sighting made it
    Score score;

    const auto make = [&](uint_t landmark, uint_t post)
    {
        for (const auto &[l, q] : made_by)
        {
            if (q == post)
            {
                ++score.n_duplicates;
                break;
            }
        }
        made_by[landmark] = post;
    };

    std::size_t step = 0;
    for (const auto &target : ROUTE)
    {
        while (std::hypot(target[0] - truth.x, target[1] - truth.y) > 0.05)
        {
            const real_t error =
                wrap_angle(std::atan2(target[1] - truth.y, target[0] - truth.x) - truth.yaw);
            const real_t turn = std::clamp(error, -MAX_TURN * DT, MAX_TURN * DT);
            const real_t distance = SPEED * DT * std::max(0.0, std::cos(error));
            const real_t mid = truth.yaw + 0.5 * turn;
            truth.x += distance * std::cos(mid);
            truth.y += distance * std::sin(mid);
            truth.yaw = wrap_angle(truth.yaw + turn);

            const real_t sd = p.distance_noise * std::sqrt(distance);
            const real_t st = std::sqrt(p.turn_noise * p.turn_noise * std::abs(turn) +
                                        p.turn_drift * p.turn_drift * distance);
            const real_t measured_distance = distance + sd * unit(rng);
            const real_t measured_turn = turn + st * unit(rng);
            slam.predict(measured_distance, measured_turn);

            if (++step % SIGHT_EVERY == 0)
            {
                const auto seen = sight(world, truth, p, rng);
                score.n_sightings += seen.size();
                if (method == Method::ids)
                {
                    std::vector<EKFSlam::Observation> observations;
                    for (const auto &s : seen)
                    {
                        if (!slam.has_landmark(s.post))
                        {
                            make(s.post, s.post);
                        }
                        observations.push_back({s.post, s.range, s.bearing});
                    }
                    slam.update(observations);
                }
                else if (method == Method::nearest_metres)
                {
                    // where each sighting puts its post, and the mapped post nearest to that
                    for (const auto &s : seen)
                    {
                        const Pose at = slam.pose();
                        const real_t a = at.yaw + s.bearing;
                        const Point where{at.x + s.range * std::cos(a),
                                          at.y + s.range * std::sin(a)};
                        uint_t best = 0;
                        real_t best_d = std::numeric_limits<real_t>::infinity();
                        for (const auto id : slam.landmark_ids())
                        {
                            const auto m = slam.landmark(id);
                            const real_t d = std::hypot(m[0] - where[0], m[1] - where[1]);
                            if (d < best_d)
                            {
                                best_d = d;
                                best = id;
                            }
                        }
                        if (best_d <= radius)
                        {
                            if (made_by[best] != s.post)
                            {
                                ++score.n_wrong;
                                ++score.confused[{s.post, made_by[best]}];
                            }
                        }
                        else
                        {
                            best = slam.n_landmarks();
                            make(best, s.post);
                        }
                        slam.update({{best, s.range, s.bearing}});
                    }
                }
                else
                {
                    std::vector<EKFSlam::Sighting> sightings;
                    for (const auto &s : seen)
                    {
                        sightings.push_back({s.range, s.bearing});
                    }
                    const auto result = slam.update_unknown(sightings);
                    for (std::size_t i = 0; i < seen.size(); ++i)
                    {
                        using Kind = EKFSlam::AssociationResult::Kind;
                        if (result.kinds[i] == Kind::added)
                        {
                            make(result.ids[i], seen[i].post);
                        }
                        else if (result.kinds[i] == Kind::matched &&
                                 made_by[result.ids[i]] != seen[i].post)
                        {
                            ++score.n_wrong;
                            ++score.confused[{seen[i].post, made_by[result.ids[i]]}];
                        }
                    }
                    score.n_discarded += result.n_discarded;
                }
            }
            const Pose at = slam.pose();
            score.max_error = std::max(score.max_error, std::hypot(at.x - truth.x, at.y - truth.y));
        }
    }
    const Pose at = slam.pose();
    score.final_error = std::hypot(at.x - truth.x, at.y - truth.y);
    score.n_landmarks = slam.n_landmarks();
    for (const auto id : slam.landmark_ids())
    {
        const auto m = slam.landmark(id);
        const auto &post = POSTS[made_by.at(id)];
        score.map_error += std::hypot(m[0] - post[0], m[1] - post[1]);
        score.landmarks.push_back(m);
        score.made_by.push_back(made_by.at(id));
    }
    score.map_error /= std::max<uint_t>(1, score.n_landmarks);
    if (method == Method::ids)
    {
        score.n_discarded += slam.n_rejected();
    }
    return score;
}

void report(const std::string &name, const Score &s)
{
    std::cout << "  " << std::left << std::setw(22) << name << std::right << std::setw(7)
              << s.n_wrong << std::setw(11) << s.n_discarded << std::setw(11) << s.n_landmarks
              << std::setw(12) << s.n_duplicates << std::fixed << std::setprecision(3)
              << std::setw(12) << s.max_error << std::setw(11) << s.final_error << std::setw(11)
              << s.map_error << "\n";
}

// "once", "twice", "3 times"
std::string times(uint_t n)
{
    return n == 1 ? "once" : (n == 2 ? "twice" : std::to_string(n) + " times");
}

// Which posts a method got wrong: mapped more than once, or taken for another post
void explain(const std::string &name, const Score &s)
{
    std::cout << "  " << name << "\n";
    bool any = false;
    std::map<uint_t, uint_t> copies;
    for (const auto post : s.made_by)
    {
        ++copies[post];
    }
    for (const auto &[post, n] : copies)
    {
        if (n > 1)
        {
            std::cout << "    post " << post << " mapped " << times(n) << "\n";
            any = true;
        }
    }
    for (const auto &[pair, n] : s.confused)
    {
        std::cout << "    post " << pair.first << " taken for post " << pair.second << " "
                  << times(n) << "\n";
        any = true;
    }
    if (!any)
    {
        std::cout << "    nothing\n";
    }
}

void run()
{
    bitsim::utils::io::print_title("1. The same loop, four ways to tell the posts apart");
    const Score ids = run(Method::ids);
    std::cout << "  " << POSTS.size() << " posts, two pairs 40 cm apart; " << ids.n_sightings
              << " sightings, each of a post within " << SENSOR_RANGE << " m\n\n";
    std::cout << "                          wrong  not used  landmarks  duplicates   max error"
                 "  end error  map error\n";
    std::cout << "                                                                       [m]"
                 "        [m]        [m]\n";
    const Score near = run(Method::nearest_metres, 0.2);
    const Score far = run(Method::nearest_metres, 0.5);
    const Score mahalanobis = run(Method::mahalanobis);
    report("ids", ids);
    report("nearest, within 0.2 m", near);
    report("nearest, within 0.5 m", far);
    report("Mahalanobis", mahalanobis);

    bitsim::utils::io::print_title("2. What went wrong");
    explain("nearest, within 0.2 m", near);
    explain("nearest, within 0.5 m", far);
    explain("Mahalanobis", mahalanobis);
}

} // namespace ekf_slam_data_association

int main()
{
    ekf_slam_data_association::run();
    return 0;
}
