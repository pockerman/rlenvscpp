#include "bitsim/worlds/chrono_line_following_world.h"

#if defined(BITSIM_CHRONO) && defined(BITSIM_OPENCV)

#include <chrono/physics/ChContactMaterialNSC.h>

#include <cmath>
#include <filesystem>
#include <stdexcept>

namespace bitsim
{
namespace worlds
{

namespace
{
sensors::FloorImage draw_floor(const LineFollowingWorldConfig &c,
                               const trajectory::RoundedRectangle &track)
{
    const real_t half_line = 0.5 * c.line_width;
    return sensors::FloorImage::draw(
        c.floor_width, c.floor_height, c.metres_per_pixel,
        [&track, half_line](real_t x, real_t y) { return track.distance(x, y) < half_line; },
        c.paper, c.ink);
}
} // namespace

CHRONO_LineFollowingWorld::CHRONO_LineFollowingWorld(const LineFollowingWorldConfig &config)
    : config_(config),
      track_(config.track_half_length, config.track_half_width, config.track_corner_radius),
      floor_(draw_floor(config_, track_))
{
    system_.SetGravitationalAcceleration(chrono::ChVector3d(0.0, 0.0, -consts::maths::G));
    system_.SetCollisionSystemType(chrono::ChCollisionSystem::Type::BULLET);
    system_.SetSolverType(chrono::ChSolver::Type::BARZILAIBORWEIN);
    system_.GetSolver()->AsIterative()->SetMaxIterations(40);

    auto material = chrono_types::make_shared<chrono::ChContactMaterialNSC>();
    material->SetFriction(static_cast<float>(config_.friction));
    material->SetRestitution(0.1f);
    ground_ = chrono_types::make_shared<chrono::ChBodyEasyBox>(20.0, 20.0, 0.1, 1000.0, true, true,
                                                               material);
    ground_->SetPos(chrono::ChVector3d(0.0, 0.0, -0.05));
    ground_->SetFixed(true);
    ground_->GetVisualShape(0)->SetColor(chrono::ChColor(0.45f, 0.45f, 0.42f));
    system_.Add(ground_);

    for (const auto &o : config_.obstacles)
    {
        auto box = chrono_types::make_shared<chrono::ChBodyEasyBox>(o.size_x, o.size_y, o.height,
                                                                    500.0, true, true, material);
        box->SetPos(chrono::ChVector3d(o.x, o.y, 0.5 * o.height));
        box->SetFixed(true);
        box->GetVisualShape(0)->SetColor(o.colour);
        system_.Add(box);
        obstacles_.push_back(box);
    }
    contacts_ = std::make_shared<rb::bitsim_chrono::ContactCounter>(obstacles_);

    robot_.load(std::filesystem::path(config_.robot_file));
    if (!robot_.get_line_sensor() || !robot_.get_sonar())
    {
        throw std::runtime_error("CHRONO_LineFollowingWorld: the robot file " + config_.robot_file +
                                 " needs a line-sensor and a front-sonar");
    }
    robot_.set_floor([this](real_t x, real_t y) { return floor_.reflectance(x, y); });
    robot_.set_world_pose(config_.start[0], config_.start[1], config_.start[2]);
    robot_.add_to_sys(system_);
    last_position_ = position();
}

void CHRONO_LineFollowingWorld::step(const control::DiffDriveVelocityCmd &command)
{
    robot_.set_velocity(command.v, command.omega);
    robot_.update(config_.step_size);
    system_.DoStepDynamics(config_.step_size);

    touching_ = contacts_->count(system_) > 0;
    const auto p = position();
    driven_ += std::hypot(p[0] - last_position_[0], p[1] - last_position_[1]);
    last_position_ = p;
}

std::array<real_t, 2> CHRONO_LineFollowingWorld::position() const
{
    return {robot_.axle_center().x(), robot_.axle_center().y()};
}

real_t CHRONO_LineFollowingWorld::ir_ahead() const
{
    const auto &elements = robot_.get_line_sensor()->infrared_backend()->elements();
    const auto &e = elements[elements.size() / 2];
    const auto world = robot_.get_chassis()->GetFrameRefToAbs().TransformPointLocalToParent(
        chrono::ChVector3d(e[0], e[1], e[2]));
    const auto ahead = world - robot_.axle_center();
    return ahead.x() * std::cos(heading()) + ahead.y() * std::sin(heading());
}

} // namespace worlds
} // namespace bitsim

#endif // BITSIM_CHRONO && BITSIM_OPENCV
