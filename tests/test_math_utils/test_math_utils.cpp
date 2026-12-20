#include "bitsim/bitsim_types.h"
#include "bitsim/maths/math_utils.h"

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <type_traits>
#include <vector>

namespace
{
using bitsim::real_t;
using bitsim::RealColVec2d;
using bitsim::maths::rk4_step;
using bitsim::maths::sign;

TEST(TestRK4, OneStepIsTheTaylorPolynomialOfOrderFour)
{
    // x' = -x: one step multiplies x by 1 - h + h^2/2 - h^3/6 + h^4/24
    const real_t h = 0.1;
    const auto f = [](real_t, const RealColVec2d &x) { return RealColVec2d(-x); };
    const RealColVec2d x = rk4_step(f, 0.0, RealColVec2d(1.0, 2.0), h);
    const real_t factor = 1.0 - h + h * h / 2.0 - h * h * h / 6.0 + h * h * h * h / 24.0;
    EXPECT_NEAR(x[0], factor, 1e-15);
    EXPECT_NEAR(x[1], 2.0 * factor, 1e-15);
}

TEST(TestRK4, IsFourthOrder)
{
    // the harmonic oscillator over one period: halving h divides the error by about 16
    const auto f = [](real_t, const RealColVec2d &x) { return RealColVec2d(x[1], -x[0]); };
    auto error = [&](int n)
    {
        const real_t h = 2.0 * M_PI / n;
        RealColVec2d x(1.0, 0.0);
        for (int i = 0; i < n; ++i)
        {
            x = rk4_step(f, i * h, x, h);
        }
        return (x - RealColVec2d(1.0, 0.0)).norm();
    };
    const real_t ratio = error(40) / error(80);
    EXPECT_NEAR(ratio, 16.0, 0.5);
}

TEST(TestRK4, UsesTheTimeOfEachStage)
{
    // x' = t^3 from t = 1: RK4 integrates a cubic in t exactly, as Simpson's rule does
    const auto f = [](real_t t, const RealColVec2d &) { return RealColVec2d(t * t * t, 0.0); };
    const real_t t = 1.0, h = 0.5;
    const RealColVec2d x = rk4_step(f, t, RealColVec2d(0.0, 0.0), h);
    EXPECT_NEAR(x[0], (std::pow(t + h, 4) - std::pow(t, 4)) / 4.0, 1e-14);
}

TEST(TestSign, IsMinusOneOrOneOfTheSameType)
{
    EXPECT_EQ(sign(-2.5), -1.0);
    EXPECT_EQ(sign(2.5), 1.0);
    EXPECT_EQ(sign(-2.5f), -1.0f);
    EXPECT_EQ(sign(-7), -1);
    EXPECT_EQ(sign(7L), 1L);
    static_assert(std::is_same_v<decltype(sign(1.0)), double>);
    static_assert(std::is_same_v<decltype(sign(1.0f)), float>);
    static_assert(std::is_same_v<decltype(sign(1)), int>);
    static_assert(sign(-3) == -1, "usable in constant expressions");
}

TEST(TestSign, ZeroCountsAsPositive)
{
    EXPECT_EQ(sign(0.0), 1.0);
    EXPECT_EQ(sign(-0.0), 1.0);
    EXPECT_EQ(sign(0), 1);
}

TEST(TestSign, OfAProductWithoutMultiplying)
{
    EXPECT_EQ(sign(-2.0, 3.0), -1.0);
    EXPECT_EQ(sign(-2.0, -3.0), 1.0);
    EXPECT_EQ(sign(0.0, -3.0), 1.0);
    // the product would overflow an int
    const int big = std::numeric_limits<int>::max();
    EXPECT_EQ(sign(big, -big), -1);
}

template <typename T>
concept HasSign = requires(T x)
{
    sign(x);
};

TEST(TestSign, TakesOnlySignedNumbers)
{
    static_assert(HasSign<double> && HasSign<int>);
    static_assert(!HasSign<unsigned>, "an unsigned number has no negative sign");
}

// The mean of 1, 2, 3 and 6 is 12 / 4 = 3; it works for any container of numbers
TEST(TestMean, IsTheSumOverTheCount)
{
    EXPECT_DOUBLE_EQ(bitsim::maths::mean(std::vector<bitsim::real_t>{1.0, 2.0, 3.0, 6.0}), 3.0);
    EXPECT_DOUBLE_EQ(bitsim::maths::mean(std::vector<bitsim::real_t>{-0.5}), -0.5);
}

} // namespace
