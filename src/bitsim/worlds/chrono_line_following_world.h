#ifndef BITSIM_WORLDS_CHRONO_LINE_FOLLOWING_WORLD_H
#define BITSIM_WORLDS_CHRONO_LINE_FOLLOWING_WORLD_H

#include "bitsim/bitsim_config.h"

#if defined(BITSIM_CHRONO) && defined(BITSIM_OPENCV)

#include "bitsim/bitsim_consts.h"
#include "bitsim/bitsim_types.h"
#include "bitsim/control/cmds/diff_drive/diff_drive_velocity_cmd.h"
#include "bitsim/rigid_bodies/chrono_robots/contact_counter.h"
#include "bitsim/rigid_bodies/chrono_robots/diff_drive_robot.h"
#include "bitsim/sensors/downward_camera.h"
#include "bitsim/trajectory/rounded_rectangle.h"

#include <boost/noncopyable.hpp>
#include <chrono/assets/ChColor.h>
#include <chrono/physics/ChBodyEasy.h>
#include <chrono/physics/ChSystemNSC.h>

#include <array>
#include <memory>
#include <string>
#include <vector>

namespace bitsim
{
namespace worlds
{

///
/// @brief A box standing on the floor, which the robot must not touch
///
struct ObstacleBox
{
    real_t x{0.0};      ///< [m] of its centre
    real_t y{0.0};      ///< [m]
    real_t size_x{0.3}; ///< [m] of its base, along x
    real_t size_y{0.3}; ///< [m] along y
    real_t height{0.4}; ///< [m]
    chrono::ChColor colour{0.85f, 0.45f, 0.1f};
};

///
/// @brief The settings of CHRONO_LineFollowingWorld. The defaults are the world of the line
/// following and state estimation examples
///
struct LineFollowingWorldConfig
{
    ///
    /// The robot; it needs a line-sensor and a front-sonar
    ///
    std::string robot_file{consts::ROBOTS_DIR + "/bitsim_diff_drive_robot.json"};
    real_t step_size{0.01}; ///< [s]
    real_t friction{0.8};   ///< between the floor, the boxes and the wheels

    // The track: a rounded rectangle centred on the origin, a dark line on light paper
    real_t track_half_length{2.2};   ///< [m] along x, to the centre of the line
    real_t track_half_width{1.4};    ///< [m] along y
    real_t track_corner_radius{0.7}; ///< [m]
    real_t line_width{0.05};         ///< [m]
    real_t floor_width{5.6};         ///< [m] the paper, along x, with room for detours
    real_t floor_height{4.6};        ///< [m] along y
    real_t metres_per_pixel{0.005};  ///< of the picture of the paper
    uchar paper{235};                ///< the brightness of the paper
    uchar ink{25};                   ///< and of the line

    ///
    /// The boxes on the floor, added in this order; by default two on the track
    ///
    std::vector<ObstacleBox> obstacles{{0.0, -1.4}, {-0.2, 1.4}};

    ///
    /// Where the robot starts: x [m], y [m] and heading [rad]. By default on the bottom side of
    /// the track, going counterclockwise
    ///
    std::array<real_t, 3> start{-1.3, -1.4, 0.0};
};

/**
 * @class CHRONO_LineFollowingWorld
 * @ingroup bitsim_worlds
 * @brief A differential drive robot on a track drawn on paper, with boxes standing on it.
 *
 * The track is a dark line along a rounded rectangle. The robot's infrared elements read the
 * picture of the paper, floor(); its sonar hears the boxes, which count as touched when the
 * robot touches them. It is the world of the line following example and the state estimation
 * examples, which drive it with control::LineDetourDriver.
 *
 * The robot is CHRONO_DiffDriveRobot, from config.robot_file; robot() gives its sensors.
 * The Chrono system is on its own: Bullet collisions and the Barzilai-Borwein solver, which
 * keep the chassis level.
 */
class CHRONO_LineFollowingWorld : private boost::noncopyable
{
  public:
    explicit CHRONO_LineFollowingWorld(const LineFollowingWorldConfig &config = {});

    ///
    /// \brief Drive at command for one step_size
    ///
    void step(const control::cmds::DiffDriveVelocityCmd &command);

    real_t time() const { return system_.GetChTime(); }

    ///
    /// \brief Where the centre of the axle is: x [m] and y [m]
    ///
    std::array<real_t, 2> position() const;

    ///
    /// \brief [rad] counterclockwise from x
    ///
    real_t heading() const { return robot_.heading(); }

    ///
    /// \brief [m] how far the centre of the axle has moved since the start, as it really did
    ///
    real_t distance_driven() const noexcept { return driven_; }

    ///
    /// \brief True while the robot touches one of the obstacles
    ///
    bool is_touching_an_obstacle() const noexcept { return touching_; }

    ///
    /// \brief [m] how far ahead of the centre of the axle the middle infrared element is
    ///
    real_t ir_ahead() const;

    const trajectory::RoundedRectangle &track() const noexcept { return track_; }

    ///
    /// \brief The paper with the line on it: what the infrared elements read, and a texture
    /// for a window. Its top left corner is the corner with the smallest x and the largest y
    ///
    const sensors::FloorImage &floor() const noexcept { return floor_; }

    ///
    /// \brief The ground, 0.1 m thick, with its top at z = 0
    ///
    const std::shared_ptr<chrono::ChBodyEasyBox> &ground() const noexcept { return ground_; }

    rb::bitsim_chrono::CHRONO_DiffDriveRobot &robot() noexcept { return robot_; }
    const rb::bitsim_chrono::CHRONO_DiffDriveRobot &robot() const noexcept { return robot_; }
    chrono::ChSystemNSC &system() noexcept { return system_; }
    const LineFollowingWorldConfig &config() const noexcept { return config_; }

  private:
    LineFollowingWorldConfig config_;
    trajectory::RoundedRectangle track_;
    sensors::FloorImage floor_;
    chrono::ChSystemNSC system_;
    std::shared_ptr<chrono::ChBodyEasyBox> ground_;
    std::vector<std::shared_ptr<chrono::ChBody>> obstacles_;
    std::shared_ptr<rb::bitsim_chrono::ContactCounter> contacts_;
    rb::bitsim_chrono::CHRONO_DiffDriveRobot robot_;
    bool touching_{false};
    real_t driven_{0.0};
    std::array<real_t, 2> last_position_{0.0, 0.0};
};

} // namespace worlds
} // namespace bitsim

#endif // BITSIM_CHRONO && BITSIM_OPENCV
#endif // BITSIM_WORLDS_CHRONO_LINE_FOLLOWING_WORLD_H
