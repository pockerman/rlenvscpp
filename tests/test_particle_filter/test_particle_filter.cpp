// The particle filter: its belief against the exact one of a linear Gaussian model, systematic
// resampling, weights kept as logarithms, a belief with two peaks, and a filter that is lost

#include "bitsim/bitsim_types.h"
#include "bitsim/estimation/particle_filter.h"

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <random>
#include <stdexcept>
#include <vector>

namespace
{
using bitsim::real_t;
using bitsim::uint_t;
using bitsim::estimation::ParticleFilter;
using bitsim::estimation::ParticleFilterConfig;

ParticleFilterConfig config(uint_t n, real_t threshold = 0.5, uint_t seed = 42)
{
    ParticleFilterConfig c;
    c.n_particles = n;
    c.resample_threshold = threshold;
    c.seed = seed;
    return c;
}

real_t gaussian_log(real_t x, real_t mean, real_t sigma)
{
    const real_t e = (x - mean) / sigma;
    return -0.5 * e * e;
}

} // namespace

TEST(TestParticleFilter, MatchesTheKalmanFilterOnALinearGaussianModel)
{
    // x' = x + 1 + N(0, 0.5^2), z = x + N(0, 0.3^2), from x ~ N(0, 1): the exact belief is a
    // Gaussian, which a Kalman filter computes
    const real_t q = 0.5 * 0.5;
    const real_t r = 0.3 * 0.3;
    const std::vector<real_t> measurements{1.2, 1.7, 3.4, 3.9, 5.2};

    ParticleFilter<real_t> pf(config(20000));
    pf.initialize([](auto &rng) { return std::normal_distribution<real_t>(0.0, 1.0)(rng); });
    real_t mean = 0.0;
    real_t var = 1.0;
    for (const real_t z : measurements)
    {
        pf.predict([&](real_t &x, auto &rng)
                   { x += 1.0 + std::normal_distribution<real_t>(0.0, std::sqrt(q))(rng); });
        pf.update([&](const real_t &x) { return gaussian_log(z, x, std::sqrt(r)); });

        mean += 1.0;
        var += q;
        const real_t k = var / (var + r);
        mean += k * (z - mean);
        var *= 1.0 - k;

        const real_t pf_mean = pf.expectation([](const real_t &x) { return x; });
        const real_t pf_var =
            pf.expectation([&](const real_t &x) { return (x - pf_mean) * (x - pf_mean); });
        EXPECT_NEAR(pf_mean, mean, 0.01);
        EXPECT_NEAR(pf_var, var, 0.05 * var);
    }
    EXPECT_GT(pf.n_resamples(), 0u);
}

TEST(TestParticleFilter, SystematicResamplingCopiesInProportionToTheWeights)
{
    // with threshold 0, update() never resamples on its own
    ParticleFilter<int> pf(config(4, 0.0));
    pf.initialize(std::vector<int>{0, 1, 2, 3});
    const std::vector<real_t> w{0.5, 0.25, 0.25, 0.0};
    ASSERT_TRUE(pf.update([&](const int &i) { return std::log(w[i]); }));
    for (int i = 0; i < 4; ++i)
    {
        EXPECT_NEAR(pf.weights()[i], w[i], 1e-12);
    }
    EXPECT_NEAR(pf.effective_sample_size(), 1.0 / (0.25 + 0.0625 + 0.0625), 1e-12);
    EXPECT_EQ(pf.n_resamples(), 0u);

    pf.resample();
    std::vector<int> count(4, 0);
    for (const int i : pf.particles())
    {
        ++count[i];
    }
    // N w copies of each, exactly, since every N w is a whole number
    EXPECT_EQ(count, (std::vector<int>{2, 1, 1, 0}));
    for (const real_t weight : pf.weights())
    {
        EXPECT_DOUBLE_EQ(weight, 0.25);
    }
    EXPECT_DOUBLE_EQ(pf.effective_sample_size(), 4.0);
    EXPECT_EQ(pf.n_resamples(), 1u);
}

TEST(TestParticleFilter, LikelihoodsTooSmallForAProductStillWeigh)
{
    // likelihoods of e^-2000 and so on: zero as numbers, but their ratios are fine
    ParticleFilter<int> pf(config(3, 0.0));
    pf.initialize(std::vector<int>{0, 1, 2});
    ASSERT_TRUE(pf.update([](const int &i) { return -2000.0 + std::log(1.0 + i); }));
    EXPECT_NEAR(pf.weights()[0], 1.0 / 6.0, 1e-12);
    EXPECT_NEAR(pf.weights()[1], 2.0 / 6.0, 1e-12);
    EXPECT_NEAR(pf.weights()[2], 3.0 / 6.0, 1e-12);
    EXPECT_EQ(pf.best(), 2);

    // and a second update multiplies, it does not replace
    ASSERT_TRUE(pf.update([](const int &i) { return i == 2 ? -3000.0 - std::log(3.0) : -3000.0; }));
    EXPECT_NEAR(pf.weights()[0], 1.0 / 4.0, 1e-12);
    EXPECT_NEAR(pf.weights()[1], 2.0 / 4.0, 1e-12);
    EXPECT_NEAR(pf.weights()[2], 1.0 / 4.0, 1e-12);
}

TEST(TestParticleFilter, HoldsABeliefWithTwoPeaks)
{
    // a sensor that measures |x|: from a flat prior, x = 3 and x = -3 explain it equally. No
    // resampling, which with no motion in between would let chance shift weight from one peak
    // to the other
    ParticleFilter<real_t> pf(config(50000, 0.0));
    pf.initialize([](auto &rng) { return std::uniform_real_distribution<real_t>(-10, 10)(rng); });
    for (int i = 0; i < 3; ++i)
    {
        pf.update([](const real_t &x) { return gaussian_log(3.0, std::abs(x), 0.2); });
    }
    const real_t right = pf.expectation([](const real_t &x) { return x > 0.0 ? 1.0 : 0.0; });
    const real_t near_a_peak = pf.expectation(
        [](const real_t &x) { return std::abs(std::abs(x) - 3.0) < 0.5 ? 1.0 : 0.0; });
    EXPECT_NEAR(right, 0.5, 0.05);
    EXPECT_GT(near_a_peak, 0.99);
    // the mean of two peaks lies between them, where there is no particle: the reason not to
    // report it as the estimate of a belief like this
    EXPECT_NEAR(pf.expectation([](const real_t &x) { return x; }), 0.0, 0.3);
}

TEST(TestParticleFilter, ALostFilterSaysSoAndChangesNothing)
{
    ParticleFilter<int> pf(config(3, 0.0));
    pf.initialize(std::vector<int>{0, 1, 2});
    ASSERT_TRUE(pf.update([](const int &i) { return static_cast<real_t>(i); }));
    const auto weights = pf.weights();
    const real_t minus_inf = -std::numeric_limits<real_t>::infinity();
    EXPECT_FALSE(pf.update([&](const int &) { return minus_inf; }));
    EXPECT_FALSE(pf.update([](const int &) { return std::nan(""); }));
    EXPECT_EQ(pf.weights(), weights);

    // one particle that explains it takes all the weight
    ASSERT_TRUE(pf.update([&](const int &i) { return i == 1 ? 0.0 : minus_inf; }));
    EXPECT_DOUBLE_EQ(pf.weights()[1], 1.0);
    EXPECT_DOUBLE_EQ(pf.effective_sample_size(), 1.0);
}

TEST(TestParticleFilter, TheSameSeedGivesTheSameRun)
{
    const auto run = [](uint_t seed)
    {
        ParticleFilter<real_t> pf(config(200, 0.5, seed));
        pf.initialize([](auto &rng) { return std::normal_distribution<real_t>(0.0, 1.0)(rng); });
        for (int i = 0; i < 5; ++i)
        {
            pf.predict([](real_t &x, auto &rng)
                       { x += std::normal_distribution<real_t>(0.0, 0.5)(rng); });
            pf.update([](const real_t &x) { return gaussian_log(1.0, x, 0.3); });
        }
        return pf.particles();
    };
    EXPECT_EQ(run(7), run(7));
    EXPECT_NE(run(7), run(8));
}

TEST(TestParticleFilter, Throws)
{
    EXPECT_THROW(ParticleFilter<real_t>(config(0)), std::invalid_argument);
    EXPECT_THROW(ParticleFilter<real_t>(config(10, 1.5)), std::invalid_argument);
    EXPECT_THROW(ParticleFilter<real_t>(config(10, -0.1)), std::invalid_argument);

    ParticleFilter<real_t> pf(config(10));
    EXPECT_THROW(pf.predict([](real_t &, auto &) {}), std::logic_error);
    EXPECT_THROW(pf.update([](const real_t &) { return 0.0; }), std::logic_error);
    EXPECT_THROW(pf.resample(), std::logic_error);
    EXPECT_THROW(pf.best(), std::logic_error);
    EXPECT_THROW(pf.initialize(std::vector<real_t>{}), std::invalid_argument);
}
