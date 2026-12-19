#ifndef BITSIM_EXAMPLES_SIM_TO_BOARD_LINE_FOLLOWER_APP_H
#define BITSIM_EXAMPLES_SIM_TO_BOARD_LINE_FOLLOWER_APP_H

// The line follower: the robot application that runs, unchanged, in the simulation and on the
// board. It sees the robot only through bitsim::runtime::DiffDriveInterfaceBase, and time only
// through the times the runner gives it, so nothing in it knows which of the two it runs on.
//
// It reads the robot's FrontCamera, a bitsim::sensors::DownwardCamera, whenever the runner has
// read it, finds where the dark line is in the image, and steers to the middle of the line: the
// arc from the axle centre to that point has the curvature 2 left / (forward^2 + left^2), the
// pure pursuit law. It slows down when the line is far to a side. When it loses the line it turns
// on the spot towards the side where it saw the line last, and after lost_time seconds without it
// gives up.

#include "bitsim/bitsim_types.h"
#include "bitsim/runtime/diff_drive_interface_base.h"
#include "bitsim/runtime/robot_app.h"
#include "bitsim/sensors/downward_camera.h"

#include <algorithm>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

namespace sim_to_board
{

using bitsim::real_t;
using bitsim::uint_t;

class LineFollowerApp : public bitsim::runtime::DiffDriveApp
{
  public:
    struct Settings
    {
        std::string camera{"FrontCamera"}; // the name of the camera in the robot file
        real_t control_period{0.05};       // [s]
        real_t cruise_speed{0.25};         // [m/s]
        real_t min_speed_ratio{0.3};       // of the cruise speed, in sharp turns
        real_t max_turn_rate{1.5};         // [rad/s]
        real_t search_turn_rate{0.6};      // [rad/s] while looking for the line
        real_t lost_time{5.0};             // [s] without the line before giving up
        real_t min_coverage{0.01};         // the part of the image that must be line
    };

    // What the camera last showed
    struct Line
    {
        bool found{false};
        real_t forward{0.0}; // where the middle of the line is: ahead of the axle [m]
        real_t left{0.0};    // and to its left [m]
    };

    LineFollowerApp() = default;
    explicit LineFollowerApp(const Settings &settings) : settings_(settings) {}

    real_t control_period() const override { return settings_.control_period; }

    void setup(bitsim::runtime::DiffDriveInterfaceBase &io) override
    {
        camera_ = io.sensors().get<bitsim::sensors::DownwardCamera>(settings_.camera);
        if (!camera_)
        {
            throw std::logic_error("LineFollowerApp: the robot has no downward camera named " +
                                   settings_.camera);
        }
    }

    void on_sensors(const std::vector<sensor_ptr> &read, real_t t) override
    {
        for (const auto &sensor : read)
        {
            if (sensor == camera_)
            {
                line_ = read_line();
                ++n_images_;
                if (line_.found)
                {
                    last_seen_ = t;
                    last_left_ = line_.left;
                }
                else
                {
                    ++n_lost_images_;
                }
            }
        }
    }

    void step(real_t t, bitsim::runtime::DiffDriveInterfaceBase &io) override
    {
        if (!line_.found)
        {
            if (t - last_seen_ > settings_.lost_time)
            {
                gave_up_ = true;
                v_ = omega_ = 0.0;
            }
            else
            {
                v_ = 0.0;
                omega_ =
                    last_left_ >= 0.0 ? settings_.search_turn_rate : -settings_.search_turn_rate;
            }
        }
        else
        {
            const real_t f = line_.forward;
            const real_t l = line_.left;
            const real_t curvature = 2.0 * l / (f * f + l * l);
            const real_t half_width = 0.5 * camera_->config().view_width;
            const real_t sideways = std::min(std::abs(l) / half_width, 1.0);
            v_ = settings_.cruise_speed * std::max(1.0 - sideways, settings_.min_speed_ratio);
            omega_ = std::clamp(v_ * curvature, -settings_.max_turn_rate, settings_.max_turn_rate);
        }
        io.set_velocity(v_, omega_);
    }

    bool done() const override { return gave_up_; }

    bool has_given_up() const { return gave_up_; }
    const Line &line() const { return line_; }
    real_t v() const { return v_; }
    real_t omega() const { return omega_; }
    uint_t n_images() const { return n_images_; }
    uint_t n_lost_images() const { return n_lost_images_; }
    const Settings &settings() const { return settings_; }

  private:
    // The middle of the dark pixels of the last image, if there are enough of them
    Line read_line() const
    {
        const auto &image = camera_->last_image();
        if (image.empty())
        {
            return {};
        }
        const auto points = camera_->line_points(image, 1, 0.6, settings_.min_coverage);
        if (points.empty())
        {
            return {};
        }
        return {true, points.front()[0], points.front()[1]};
    }

    Settings settings_{};
    std::shared_ptr<bitsim::sensors::DownwardCamera> camera_;
    Line line_;
    real_t last_seen_{0.0};
    real_t last_left_{0.0};
    real_t v_{0.0};
    real_t omega_{0.0};
    bool gave_up_{false};
    uint_t n_images_{0};
    uint_t n_lost_images_{0};
};

} // namespace sim_to_board

#endif // BITSIM_EXAMPLES_SIM_TO_BOARD_LINE_FOLLOWER_APP_H
