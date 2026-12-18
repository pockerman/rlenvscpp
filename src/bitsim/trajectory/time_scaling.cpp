#include "bitsim/trajectory/time_scaling.h"
#include "bitsim/bitsim_consts.h"

#include <algorithm>
#include <stdexcept>

namespace bitsim
{
namespace trajectory
{

TimeScaling::TimeScaling(real_t duration) : duration_(duration)
{
    // s(t) divides by T and T^2, so a duration within the tolerance of zero is no duration
    if (duration <= consts::TOLERANCE)
    {
        throw std::invalid_argument("TimeScaling: the duration must be positive");
    }
}

real_t TimeScaling::clamp_(real_t t) const noexcept { return std::clamp(t, 0.0, duration_); }

// ---------------------------------------------------------------------------
// Cubic
// ---------------------------------------------------------------------------

real_t CubicTimeScaling::s(real_t t) const
{
    const real_t tau = clamp_(t) / duration_;
    return tau * tau * (3.0 - 2.0 * tau);
}

real_t CubicTimeScaling::ds(real_t t) const
{
    if (t < 0.0 || t > duration_)
    {
        return 0.0;
    }
    const real_t tau = t / duration_;
    return 6.0 * tau * (1.0 - tau) / duration_;
}

real_t CubicTimeScaling::dds(real_t t) const
{
    if (t < 0.0 || t > duration_)
    {
        return 0.0;
    }
    const real_t tau = t / duration_;
    return (6.0 - 12.0 * tau) / (duration_ * duration_);
}

// ---------------------------------------------------------------------------
// Quintic
// ---------------------------------------------------------------------------

real_t QuinticTimeScaling::s(real_t t) const
{
    const real_t tau = clamp_(t) / duration_;
    return tau * tau * tau * (10.0 - 15.0 * tau + 6.0 * tau * tau);
}

real_t QuinticTimeScaling::ds(real_t t) const
{
    if (t < 0.0 || t > duration_)
    {
        return 0.0;
    }
    const real_t tau = t / duration_;
    return 30.0 * tau * tau * (1.0 - tau) * (1.0 - tau) / duration_;
}

real_t QuinticTimeScaling::dds(real_t t) const
{
    if (t < 0.0 || t > duration_)
    {
        return 0.0;
    }
    const real_t tau = t / duration_;
    return 60.0 * tau * (1.0 - tau) * (1.0 - 2.0 * tau) / (duration_ * duration_);
}

// ---------------------------------------------------------------------------
// Trapezoidal
// ---------------------------------------------------------------------------

TrapezoidalTimeScaling::TrapezoidalTimeScaling(real_t duration, real_t cruise_speed)
    : TimeScaling(duration), v_(cruise_speed), a_(0.0), ta_(0.0)
{
    // v T = 1 leaves no time to accelerate, and v T = 2 is the triangle; with_accel_share(T, 1/2)
    // gives v T = 2 up to rounding, hence the tolerance at both ends
    const real_t vt = cruise_speed * duration;
    if (vt <= 1.0 + consts::TOLERANCE || vt > 2.0 + consts::TOLERANCE)
    {
        throw std::invalid_argument("TrapezoidalTimeScaling: the cruise speed must be in "
                                    "(1/T, 2/T]");
    }
    ta_ = duration - 1.0 / cruise_speed;
    a_ = cruise_speed / ta_;
}

TrapezoidalTimeScaling TrapezoidalTimeScaling::with_accel_share(real_t duration, real_t accel_share)
{
    if (accel_share <= 0.0 || accel_share > 0.5)
    {
        throw std::invalid_argument("TrapezoidalTimeScaling: the share must be in (0, 1/2]");
    }
    // ta = T - 1/v = share T
    return TrapezoidalTimeScaling(duration, 1.0 / ((1.0 - accel_share) * duration));
}

real_t TrapezoidalTimeScaling::s(real_t t) const
{
    t = clamp_(t);
    if (t < ta_)
    {
        return 0.5 * a_ * t * t;
    }
    if (t <= duration_ - ta_)
    {
        return v_ * t - 0.5 * v_ * ta_;
    }
    const real_t left = duration_ - t;
    return 1.0 - 0.5 * a_ * left * left;
}

real_t TrapezoidalTimeScaling::ds(real_t t) const
{
    if (t < 0.0 || t > duration_)
    {
        return 0.0;
    }
    if (t < ta_)
    {
        return a_ * t;
    }
    if (t <= duration_ - ta_)
    {
        return v_;
    }
    return a_ * (duration_ - t);
}

real_t TrapezoidalTimeScaling::dds(real_t t) const
{
    if (t < 0.0 || t > duration_)
    {
        return 0.0;
    }
    if (t < ta_)
    {
        return a_;
    }
    if (t <= duration_ - ta_)
    {
        return 0.0;
    }
    return -a_;
}

// ---------------------------------------------------------------------------
// PointToPoint
// ---------------------------------------------------------------------------

PointToPoint::PointToPoint(RealColVec start, const RealColVec &end,
                           std::shared_ptr<const TimeScaling> timing)
    : start_(std::move(start)), timing_(std::move(timing))
{
    if (start_.size() != end.size())
    {
        throw std::invalid_argument("PointToPoint: the start and the end must have the same size");
    }
    if (!timing_)
    {
        throw std::invalid_argument("PointToPoint needs a time scaling");
    }
    delta_ = end - start_;
}

RealColVec PointToPoint::position(real_t t) const { return start_ + timing_->s(t) * delta_; }

RealColVec PointToPoint::velocity(real_t t) const { return timing_->ds(t) * delta_; }

RealColVec PointToPoint::acceleration(real_t t) const { return timing_->dds(t) * delta_; }

} // namespace trajectory
} // namespace bitsim
