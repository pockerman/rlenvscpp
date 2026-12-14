#ifndef BITSIM_ESTIMATION_PARTICLE_FILTER_H
#define BITSIM_ESTIMATION_PARTICLE_FILTER_H

#include "bitsim/bitsim_types.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <random>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

namespace bitsim
{
namespace estimation
{

///
/// @brief The configuration of a ParticleFilter
///
struct ParticleFilterConfig
{
    ///
    /// @brief The number of particles
    ///
    uint_t n_particles{1000};

    ///
    /// @brief update() resamples when the effective sample size falls below this fraction of
    /// the number of particles: 1 resamples after every update, 0 never
    ///
    real_t resample_threshold{0.5};

    ///
    /// @brief The seed of the filter's random number generator
    ///
    uint_t seed{42};
};

/**
 * @class ParticleFilter
 * @brief A belief kept as a cloud of weighted samples, the particles: sequential importance
 * resampling, of which Monte Carlo localisation is the best known use.
 *
 * A Kalman filter keeps the belief as one Gaussian, a mean and a covariance. That is enough while
 * the belief has one peak, and the models are near enough to linear about it. A robot that wakes
 * up somewhere in a known building, or one that sees the same corridor from two places, has a
 * belief with many peaks, and no Gaussian can hold it. A particle filter holds any belief, with
 * as many particles as it takes.
 *
 * Each step has two halves.
 * - **predict(move)** moves every particle as the robot moved, with noise drawn afresh for each:
 *   `move(state, rng)` changes `state` in place, drawing from `rng`. The cloud spreads, as the
 *   robot's uncertainty grows.
 * - **update(log_likelihood)** weighs every particle by how well it explains a measurement:
 *   `log_likelihood(state)` is \f$\log p(z \mid x)\f$, up to a constant. The weights are kept as
 *   logarithms and normalised by their largest, so that a likelihood of a hundred beams, which
 *   underflows as a product, still weighs correctly.
 *
 * When most of the weight sits on a few particles, the rest are wasted. The effective sample size
 * \f$N_{\text{eff}} = 1 / \sum_i w_i^2\f$ of normalised weights \f$w_i\f$ says how many particles
 * are pulling their weight; when it falls below `resample_threshold` times the number of
 * particles, update() resamples. Resampling is systematic: one random offset, then evenly spaced
 * picks through the cumulative weights. A particle of weight \f$w\f$ is copied
 * \f$\lfloor N w \rfloor\f$ or \f$\lceil N w \rceil\f$ times, with less noise than drawing
 * \f$N\f$ times at random. After it, every particle weighs \f$1/N\f$.
 *
 * If no particle explains a measurement at all, every log-likelihood \f$-\infty\f$, update()
 * returns false and leaves the weights as they were: the filter is lost, and the caller decides
 * what to do, such as start again from the prior.
 *
 * The state can be any copyable type: a pose, a vector, a struct of a robot and its sensor biases.
 *
 * @tparam StateType The type of a particle
 */
template <typename StateType> class ParticleFilter
{
  public:
    using state_type = StateType;
    using config_type = ParticleFilterConfig;
    using rng_type = std::mt19937;

    explicit ParticleFilter(const ParticleFilterConfig &config);

    ///
    /// @brief Start from `config().n_particles` draws of `sample(rng)`, the prior, with equal
    /// weights
    ///
    template <typename Sample> void initialize(Sample &&sample);

    ///
    /// @brief Start from the given particles, with equal weights. There may be any positive
    /// number of them; it becomes the number of particles
    ///
    void initialize(std::vector<state_type> particles);

    ///
    /// @brief Move every particle: `move(state, rng)` changes `state` in place
    ///
    template <typename Move> void predict(Move &&move);

    ///
    /// @brief Weigh every particle by `log_likelihood(state)`, then resample if the effective
    /// sample size is too small. Returns false, and changes nothing, if no particle has a finite
    /// log-likelihood
    ///
    template <typename LogLikelihood> bool update(LogLikelihood &&log_likelihood);

    ///
    /// @brief Resample now, systematically, whatever the effective sample size
    ///
    void resample();

    ///
    /// @brief \f$1 / \sum_i w_i^2\f$: from 1, all the weight on one particle, to the number of
    /// particles, all weights equal
    ///
    real_t effective_sample_size() const;

    ///
    /// @brief The particle with the largest weight
    ///
    const state_type &best() const;

    ///
    /// @brief The weighted mean of `f(state)` over the particles; `f` returns a number or a
    /// type with + and * by a number, such as an Eigen vector
    ///
    template <typename F> auto expectation(F &&f) const;

    const std::vector<state_type> &particles() const noexcept { return particles_; }

    ///
    /// @brief The normalised weights, which add up to 1
    ///
    const std::vector<real_t> &weights() const noexcept { return weights_; }

    uint_t n_particles() const noexcept { return static_cast<uint_t>(particles_.size()); }

    ///
    /// @brief How many times the filter has resampled since it was initialised
    ///
    uint_t n_resamples() const noexcept { return n_resamples_; }

    const ParticleFilterConfig &config() const noexcept { return config_; }

    ///
    /// @brief The filter's random number generator, for drawing anything the caller needs in
    /// step with it
    ///
    rng_type &rng() noexcept { return rng_; }

  private:
    ParticleFilterConfig config_;
    rng_type rng_;
    std::vector<state_type> particles_;
    std::vector<real_t> weights_;
    std::vector<real_t> log_weights_;
    uint_t n_resamples_{0};

    void check_initialized_(const char *what) const;
};

template <typename StateType>
ParticleFilter<StateType>::ParticleFilter(const ParticleFilterConfig &config)
    : config_(config), rng_(static_cast<rng_type::result_type>(config.seed))
{
    if (config_.n_particles == 0)
    {
        throw std::invalid_argument("ParticleFilter: n_particles must be positive");
    }
    if (config_.resample_threshold < 0.0 || config_.resample_threshold > 1.0)
    {
        throw std::invalid_argument("ParticleFilter: resample_threshold must be in [0, 1]");
    }
}

template <typename StateType>
template <typename Sample>
void ParticleFilter<StateType>::initialize(Sample &&sample)
{
    std::vector<state_type> particles;
    particles.reserve(config_.n_particles);
    for (uint_t i = 0; i < config_.n_particles; ++i)
    {
        particles.push_back(sample(rng_));
    }
    initialize(std::move(particles));
}

template <typename StateType>
void ParticleFilter<StateType>::initialize(std::vector<state_type> particles)
{
    if (particles.empty())
    {
        throw std::invalid_argument("ParticleFilter: no particles to start from");
    }
    particles_ = std::move(particles);
    const auto n = particles_.size();
    weights_.assign(n, 1.0 / static_cast<real_t>(n));
    log_weights_.assign(n, 0.0);
    n_resamples_ = 0;
}

template <typename StateType>
void ParticleFilter<StateType>::check_initialized_(const char *what) const
{
    if (particles_.empty())
    {
        throw std::logic_error(std::string("ParticleFilter: initialize() before ") + what);
    }
}

template <typename StateType>
template <typename Move>
void ParticleFilter<StateType>::predict(Move &&move)
{
    check_initialized_("predict()");
    for (auto &p : particles_)
    {
        move(p, rng_);
    }
}

template <typename StateType>
template <typename LogLikelihood>
bool ParticleFilter<StateType>::update(LogLikelihood &&log_likelihood)
{
    check_initialized_("update()");
    const auto n = particles_.size();
    std::vector<real_t> updated(n);
    real_t largest = -std::numeric_limits<real_t>::infinity();
    for (std::size_t i = 0; i < n; ++i)
    {
        const real_t l = static_cast<real_t>(log_likelihood(std::as_const(particles_[i])));
        // NaN counts as no explanation at all
        updated[i] = std::isnan(l) ? -std::numeric_limits<real_t>::infinity() : log_weights_[i] + l;
        largest = std::max(largest, updated[i]);
    }
    if (!std::isfinite(largest))
    {
        return false;
    }

    real_t total = 0.0;
    for (std::size_t i = 0; i < n; ++i)
    {
        log_weights_[i] = updated[i] - largest;
        weights_[i] = std::exp(log_weights_[i]);
        total += weights_[i];
    }
    const real_t log_total = std::log(total);
    for (std::size_t i = 0; i < n; ++i)
    {
        weights_[i] /= total;
        log_weights_[i] -= log_total;
    }

    if (effective_sample_size() < config_.resample_threshold * static_cast<real_t>(n))
    {
        resample();
    }
    return true;
}

template <typename StateType> void ParticleFilter<StateType>::resample()
{
    check_initialized_("resample()");
    const auto n = particles_.size();
    const real_t step = 1.0 / static_cast<real_t>(n);
    std::uniform_real_distribution<real_t> offset(0.0, step);
    real_t target = offset(rng_);
    real_t cumulative = weights_[0];
    std::size_t j = 0;
    std::vector<state_type> resampled;
    resampled.reserve(n);
    for (std::size_t i = 0; i < n; ++i)
    {
        // the last particle catches what rounding leaves of the cumulative sum
        while (target > cumulative && j + 1 < n)
        {
            ++j;
            cumulative += weights_[j];
        }
        resampled.push_back(particles_[j]);
        target += step;
    }
    particles_ = std::move(resampled);
    weights_.assign(n, step);
    log_weights_.assign(n, std::log(step));
    ++n_resamples_;
}

template <typename StateType> real_t ParticleFilter<StateType>::effective_sample_size() const
{
    check_initialized_("effective_sample_size()");
    real_t sum = 0.0;
    for (const auto w : weights_)
    {
        sum += w * w;
    }
    return 1.0 / sum;
}

template <typename StateType>
const typename ParticleFilter<StateType>::state_type &ParticleFilter<StateType>::best() const
{
    check_initialized_("best()");
    const auto itr = std::max_element(weights_.begin(), weights_.end());
    return particles_[static_cast<std::size_t>(itr - weights_.begin())];
}

template <typename StateType>
template <typename F>
auto ParticleFilter<StateType>::expectation(F &&f) const
{
    check_initialized_("expectation()");
    // the type f returns, so that an expression of Eigen is evaluated, not kept
    using value_type = std::decay_t<decltype(f(particles_[0]))>;
    value_type sum = f(particles_[0]) * weights_[0];
    for (std::size_t i = 1; i < particles_.size(); ++i)
    {
        sum = sum + f(particles_[i]) * weights_[i];
    }
    return sum;
}

} // namespace estimation
} // namespace bitsim

#endif // BITSIM_ESTIMATION_PARTICLE_FILTER_H
