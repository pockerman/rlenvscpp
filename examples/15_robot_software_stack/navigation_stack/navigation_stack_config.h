#ifndef BITSIM_EXAMPLES_NAVIGATION_STACK_CONFIG_H
#define BITSIM_EXAMPLES_NAVIGATION_STACK_CONFIG_H

// The configuration of navigation_stack, as navigation_stack.json gives it: the seed, how long a
// run may last, how often the robot's true pose is sampled, the application's mission and
// parameters, and the runs, each with its stack file. Every value is checked as it is read.

#include "bitsim/bitsim_types.h"
#include "bitsim/geometry/geom_point.h"
#include "bitsim/utils/io/json_file_reader.h"

#include <filesystem>
#include <stdexcept>
#include <string>
#include <vector>

namespace navigation_stack
{

using bitsim::real_t;
using bitsim::uint_t;
using bitsim::utils::io::JSONFileReader;
using json = nlohmann::json;

// A point of the floor [m]
using Point = bitsim::geometry::GeomPoint<2>;

inline real_t positive(const json &object, const std::string &key)
{
    const auto value = object.at(key).get<real_t>();
    if (!(value > 0.0))
    {
        throw std::invalid_argument("navigation_stack: " + key + " must be positive");
    }
    return value;
}

inline Point point(const json &value)
{
    return {value.at(0).get<real_t>(), value.at(1).get<real_t>()};
}

// The application: where it starts, the goals of its mission, and how it drives, localises and
// maps
struct AppConfig
{
    explicit AppConfig(const json &app);

    Point start;      // where the robot is placed [m]
    real_t start_yaw; // its heading there [rad]
    std::vector<Point> goals;
    real_t control_period; // between two steps [s]
    real_t speed;          // forward, on the path [m/s]
    real_t lookahead;      // of pure pursuit [m]
    real_t turn_in_place;  // turn on the spot when the path is this far off [rad]
    real_t turn_rate;      // and turn at this rate [rad/s]
    real_t goal_tolerance; // a goal is reached this close [m]
    real_t clearance;      // the path keeps the axle this far from the obstacles [m]
    real_t plan_cell;      // the cells of the planning grid [m]
    real_t map_cell;       // the cells of the map [m]
    real_t map_margin;     // the map reaches this far past the walls [m]
    uint_t n_range_beams;  // of each scan, that correct the pose
};

inline AppConfig::AppConfig(const json &app)
    : start(point(app.at("start"))), start_yaw(app.at("start_yaw").get<real_t>()),
      control_period(positive(app, "control_period")), speed(positive(app, "speed")),
      lookahead(positive(app, "lookahead")), turn_in_place(positive(app, "turn_in_place")),
      turn_rate(positive(app, "turn_rate")), goal_tolerance(positive(app, "goal_tolerance")),
      clearance(positive(app, "clearance")), plan_cell(positive(app, "plan_cell")),
      map_cell(positive(app, "map_cell")), map_margin(positive(app, "map_margin")),
      n_range_beams(app.at("n_range_beams").get<uint_t>())
{
    for (const auto &goal : app.at("goals"))
    {
        goals.push_back(point(goal));
    }
    if (goals.empty())
    {
        throw std::invalid_argument("navigation_stack: the mission needs goals");
    }
}

// A run: a title and the stack file, found next to the configuration file
struct RunConfig
{
    RunConfig(const json &run, const std::filesystem::path &directory);

    std::string title;
    std::filesystem::path stack;
};

inline RunConfig::RunConfig(const json &run, const std::filesystem::path &directory)
    : title(run.at("title").get<std::string>()),
      stack(directory / run.at("stack").get<std::string>())
{
}

// Everything in the configuration file
struct ExampleConfig
{
    ExampleConfig(const JSONFileReader &file, const std::filesystem::path &directory);

    // The configuration in the file at path
    static ExampleConfig read_from_file(const std::filesystem::path &path);

    uint_t seed;
    real_t time_limit;  // [s] a run stops then if the mission is not done
    real_t sample_step; // [s] between two samples of the true pose
    AppConfig app;
    std::vector<RunConfig> runs;
};

inline ExampleConfig::ExampleConfig(const JSONFileReader &file,
                                    const std::filesystem::path &directory)
    : seed(file.get_not_negative<uint_t>("seed")),
      time_limit(file.get_positive<real_t>("time_limit")),
      sample_step(file.get_positive<real_t>("sample_step")), app(file.get("app"))
{
    for (const auto &run : file.get("runs"))
    {
        runs.emplace_back(run, directory);
    }
}

inline ExampleConfig ExampleConfig::read_from_file(const std::filesystem::path &path)
{
    JSONFileReader file(path);
    file.open();
    return ExampleConfig(file, path.parent_path());
}

} // namespace navigation_stack
#endif // BITSIM_EXAMPLES_NAVIGATION_STACK_CONFIG_H
