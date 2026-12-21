#ifndef BITSIM_MATHS_MATH_UTILS_H
#define BITSIM_MATHS_MATH_UTILS_H

#include "bitsim/bitsim_types.h"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <numeric>
#include <type_traits>
#include <vector>

namespace bitsim
{
namespace maths
{

///
/// \brief The sign of x, as a T: -1 if x is negative, 1 otherwise, so that zero counts as positive
/// \tparam T a signed arithmetic type: a floating point type or a signed integer
///
template <typename T>
requires std::is_arithmetic_v<T> && std::is_signed_v<T>
constexpr T sign(T x) noexcept { return x < T(0) ? T(-1) : T(1); }

///
/// \brief The sign of the product x * y, as a T: 1 if either is zero, as sign(0) is. It does not
/// multiply them, so it cannot overflow
///
template <typename T>
requires std::is_arithmetic_v<T> && std::is_signed_v<T>
constexpr T sign(T x, T y) noexcept
{
    const bool positive = x == T(0) || y == T(0) || (x < T(0)) == (y < T(0));
    return positive ? T(1) : T(-1);
}

///
/// \brief Compute the sum of squares of the elements of the given vector
/// \param vec The vector
/// \return sum of squares
template <typename T> T sum_sqr(const DynVec<T> &vec)
{

    T sum_ = T(0);
    for (index_t i = 0; i < vec.size(); ++i)
    {
        sum_ += vec[i] * vec[i];
    }

    return sum_;
}

///
/// \fn sqr
/// \brief Returns the square of the given argument.
/// T should support the multiplication operation with itself
///
template <typename T> T sqr(const T &v) { return v * v; }

///
/// \brief The angle [rad] wrapped to \f$(-\pi, \pi]\f$, so that angles that differ by whole
/// turns compare equal
///
inline real_t wrap_angle(real_t angle) { return std::atan2(std::sin(angle), std::cos(angle)); }

///
/// \brief One step of the classical fourth order Runge-Kutta method for \f$\dot x = f(t, x)\f$
/// \param f the derivative, called as f(t, x) and returning a State
/// \param t the time at the start of the step
/// \param x the state at t
/// \param h the step
/// \return the state at t + h
///
/// State is any type with + and scalar *, such as an Eigen vector.
///
template <typename State, typename Derivative>
State rk4_step(const Derivative &f, real_t t, const State &x, real_t h)
{
    const State k1 = f(t, x);
    const State k2 = f(t + 0.5 * h, State(x + 0.5 * h * k1));
    const State k3 = f(t + 0.5 * h, State(x + 0.5 * h * k2));
    const State k4 = f(t + h, State(x + h * k3));
    return x + h / 6.0 * (k1 + 2.0 * k2 + 2.0 * k3 + k4);
}

///
/// \brief Returns the index of the element that has the maximum
/// value in the array. Implementation taken from
/// http://www.jclay.host/dev-journal/simple_cpp_argmax_argmin.html
///
template <typename VectorType> uint_t arg_max(const VectorType &vec)
{
    return static_cast<uint_t>(
        std::distance(vec.begin(), std::max_element(vec.begin(), vec.end())));
}

///
/// \brief Returns the index of the element that has the minimum
/// value in the array. Implementation taken from
/// http://www.jclay.host/dev-journal/simple_cpp_argmax_argmin.html
///
template <typename VectorType> uint_t arg_min(const VectorType &vec)
{
    return static_cast<uint_t>(
        std::distance(vec.begin(), std::min_element(vec.begin(), vec.end())));
}

///
/// \brief Returns the max element in the vector
///
template <typename VectorType> typename VectorType::value_type max(const VectorType &vec)
{
    return *std::max_element(vec.begin(), vec.end());
}

///
/// \brief Returns the minimum element in the vector
///
template <typename VectorType> typename VectorType::value_type min(const VectorType &vec)
{
    return *std::min_element(vec.begin(), vec.end());
}

///
/// \brief Returns the mean of the elements of the vector, which must not be empty
///
template <typename VectorType> typename VectorType::value_type mean(const VectorType &vec)
{
    using value_type = typename VectorType::value_type;
    return std::accumulate(vec.begin(), vec.end(), value_type(0)) /
           static_cast<value_type>(vec.size());
}

namespace
{

///
/// \brief Return a value in the linear sequence in the range
/// [start, stop]. The index parameter is the current number
/// in the sequence of the n total numbers we are about to
/// generate
///
template <typename T> auto lin_value(T start, T stop, uint_t index, uint_t n)
{

    assert(n > 1 && index < n);
    const auto amount = static_cast<T>(index) / (n - 1);
    const auto v = std::lerp(start, stop, amount);
    return v;
}

} // namespace

///
/// \brief Generate n evenly linearly spaced numbers between
/// [start, stop]. Analogous to NumPy linspace.
///
template <typename T> std::vector<T> lin_space(T start, T stop, uint_t n)
{

    auto v = std::vector<T>{};
    v.reserve(n);
    for (auto i = 0u; i < n; ++i)
    {
        v.push_back(lin_value(start, stop, i, n));
    }
    return v;
}

} // namespace maths
} // namespace bitsim

#endif // BITSIM_MATHS_MATH_UTILS_H
