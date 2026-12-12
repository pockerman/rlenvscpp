#ifndef BITSIM_GEOMETRY_GEOM_POINT_H
#define BITSIM_GEOMETRY_GEOM_POINT_H

#include "bitsim/bitsim_types.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <initializer_list>
#include <ostream>
#include <stdexcept>
#include <string>
#include <tuple>
#include <vector>

namespace bitsim
{
namespace geometry
{

///
/// @brief A point in spacedim dimensions: its coordinates, and the arithmetic of points.
///
/// It is a value, the size of its coordinates, that copies as plain data. It reads like an array,
/// `p[0]`, `p.x()`, a range-for over the coordinates or `auto [x, y] = p`, and is made from a
/// braced list of exactly spacedim values, `GeomPoint<2> p{1.0, 2.0}`, or from a
/// `std::array<T, spacedim>`.
///
template <int spacedim, typename T = real_t> class GeomPoint
{
    static_assert(spacedim > 0, "A point has at least one coordinate");

  public:
    using value_type = T;
    using iterator = typename std::array<T, spacedim>::iterator;
    using const_iterator = typename std::array<T, spacedim>::const_iterator;

    ///
    /// @brief The number of coordinates
    ///
    static constexpr int dimension = spacedim;

    ///
    /// @brief Every coordinate the given value, zero by default
    ///
    constexpr explicit GeomPoint(T val = T()) { data_.fill(val); }

    ///
    /// @brief The coordinates of an array
    ///
    constexpr GeomPoint(const std::array<T, spacedim> &data) : data_(data) {}

    ///
    /// @brief The first spacedim values of a container that has operator[]
    ///
    template <typename Container> explicit GeomPoint(const Container &data);

    ///
    /// @brief Exactly spacedim values. Throws std::logic_error for another number
    ///
    GeomPoint(std::initializer_list<T> list) { assign_(list); }

    GeomPoint &operator=(std::initializer_list<T> list)
    {
        assign_(list);
        return *this;
    }

    GeomPoint &operator+=(const GeomPoint &other);
    GeomPoint &operator-=(const GeomPoint &other);
    GeomPoint &operator*=(T factor);
    GeomPoint &operator/=(T factor) { return *this *= static_cast<T>(1) / factor; }

    ///
    /// @brief Multiply every coordinate by factor
    ///
    void scale(T factor) { *this *= factor; }

    ///
    /// @brief Multiply each coordinate by its factor
    ///
    void scale(const std::vector<T> &factors);

    ///
    /// @brief Every coordinate zero
    ///
    void zero() { data_.fill(T()); }

    ///
    /// @brief Add factor times p
    ///
    void add_scaled(const GeomPoint &p, T factor);

    constexpr T &operator[](uint_t i) { return data_[i]; }
    constexpr const T &operator[](uint_t i) const { return data_[i]; }
    constexpr T entry(uint_t i) const { return data_[i]; }

    ///
    /// @brief The first, second and third coordinates, for a point that has them
    ///
    constexpr T &x() { return data_[0]; }
    constexpr const T &x() const { return data_[0]; }
    constexpr T &y() requires(spacedim >= 2) { return data_[1]; }
    constexpr const T &y() const requires(spacedim >= 2) { return data_[1]; }
    constexpr T &z() requires(spacedim >= 3) { return data_[2]; }
    constexpr const T &z() const requires(spacedim >= 3) { return data_[2]; }

    ///
    /// @brief The coordinates
    ///
    constexpr const std::array<T, spacedim> &coordinates() const noexcept { return data_; }

    constexpr iterator begin() noexcept { return data_.begin(); }
    constexpr iterator end() noexcept { return data_.end(); }
    constexpr const_iterator begin() const noexcept { return data_.begin(); }
    constexpr const_iterator end() const noexcept { return data_.end(); }
    static constexpr std::size_t size() noexcept { return spacedim; }

    /// The largest and the smallest coordinate
    T max() const { return *std::max_element(data_.begin(), data_.end()); }
    T min() const { return *std::min_element(data_.begin(), data_.end()); }

    /// The Euclidean distance to another point
    T distance(const GeomPoint &other) const { return std::sqrt((*this - other).square_sum()); }

    /// The Euclidean length of the point taken as a vector
    T L2_norm() const { return std::sqrt(square_sum()); }

    T dot(const GeomPoint &other) const;
    T square_sum() const { return dot(*this); }

    std::ostream &print_point_info(std::ostream &out) const;

    ///
    /// @brief The coordinates, separated by commas
    ///
    std::string to_string() const;

    ///
    /// @brief The coordinate I, for structured bindings, `auto [x, y] = p`
    ///
    template <std::size_t I> constexpr T &get() & { return std::get<I>(data_); }
    template <std::size_t I> constexpr const T &get() const & { return std::get<I>(data_); }
    template <std::size_t I> constexpr T get() && { return std::get<I>(data_); }

    friend bool operator==(const GeomPoint &, const GeomPoint &) = default;

    ///
    /// @brief Lexicographic, so that points can be keys of ordered containers
    ///
    friend auto operator<=>(const GeomPoint &, const GeomPoint &) = default;

    friend GeomPoint operator+(GeomPoint a, const GeomPoint &b) { return a += b; }
    friend GeomPoint operator-(GeomPoint a, const GeomPoint &b) { return a -= b; }
    friend GeomPoint operator-(GeomPoint a) { return a *= static_cast<T>(-1); }
    friend GeomPoint operator*(GeomPoint a, T factor) { return a *= factor; }
    friend GeomPoint operator*(T factor, GeomPoint a) { return a *= factor; }
    friend GeomPoint operator/(GeomPoint a, T factor) { return a /= factor; }

  private:
    void assign_(std::initializer_list<T> list);

    std::array<T, spacedim> data_{};
};

template <int spacedim, typename T>
template <typename Container>
GeomPoint<spacedim, T>::GeomPoint(const Container &data)
{
    for (int i = 0; i < spacedim; ++i)
    {
        data_[i] = data[i];
    }
}

template <int spacedim, typename T>
void GeomPoint<spacedim, T>::assign_(std::initializer_list<T> list)
{
    if (list.size() != static_cast<std::size_t>(spacedim))
    {
        throw std::logic_error("A point of " + std::to_string(spacedim) +
                               " coordinates cannot be made from " + std::to_string(list.size()) +
                               " values");
    }
    std::copy(list.begin(), list.end(), data_.begin());
}

template <int spacedim, typename T>
GeomPoint<spacedim, T> &GeomPoint<spacedim, T>::operator+=(const GeomPoint &other)
{
    for (int i = 0; i < spacedim; ++i)
    {
        data_[i] += other.data_[i];
    }
    return *this;
}

template <int spacedim, typename T>
GeomPoint<spacedim, T> &GeomPoint<spacedim, T>::operator-=(const GeomPoint &other)
{
    for (int i = 0; i < spacedim; ++i)
    {
        data_[i] -= other.data_[i];
    }
    return *this;
}

template <int spacedim, typename T>
GeomPoint<spacedim, T> &GeomPoint<spacedim, T>::operator*=(T factor)
{
    for (auto &value : data_)
    {
        value *= factor;
    }
    return *this;
}

template <int spacedim, typename T>
void GeomPoint<spacedim, T>::scale(const std::vector<T> &factors)
{
    for (int i = 0; i < spacedim; ++i)
    {
        data_[i] *= factors.at(i);
    }
}

template <int spacedim, typename T>
void GeomPoint<spacedim, T>::add_scaled(const GeomPoint &p, T factor)
{
    for (int i = 0; i < spacedim; ++i)
    {
        data_[i] += p.data_[i] * factor;
    }
}

template <int spacedim, typename T> T GeomPoint<spacedim, T>::dot(const GeomPoint &other) const
{
    T result = T();
    for (int i = 0; i < spacedim; ++i)
    {
        result += data_[i] * other.data_[i];
    }
    return result;
}

template <int spacedim, typename T>
std::ostream &GeomPoint<spacedim, T>::print_point_info(std::ostream &out) const
{
    out << "( ";
    for (int i = 0; i < spacedim; ++i)
    {
        out << data_[i] << (i + 1 < spacedim ? "," : "");
    }
    return out << " )";
}

template <int spacedim, typename T> std::string GeomPoint<spacedim, T>::to_string() const
{
    std::string result;
    for (int i = 0; i < spacedim; ++i)
    {
        result += std::to_string(data_[i]) + (i + 1 < spacedim ? "," : "");
    }
    return result;
}

template <int spacedim, typename T>
std::ostream &operator<<(std::ostream &out, const GeomPoint<spacedim, T> &p)
{
    return p.print_point_info(out);
}

///
/// @brief The point scaled by factor; p is not changed
///
template <int spacedim, typename T>
GeomPoint<spacedim, T> scale(const GeomPoint<spacedim, T> &p, T factor)
{
    return p * factor;
}

///
/// @brief The point with each coordinate scaled by its factor; p is not changed
///
template <int spacedim, typename T>
GeomPoint<spacedim, T> scale(GeomPoint<spacedim, T> p, const std::vector<T> &factors)
{
    p.scale(factors);
    return p;
}

///
/// @brief The point with the absolute value of each coordinate
///
template <int spacedim, typename T> GeomPoint<spacedim, T> abs(GeomPoint<spacedim, T> p)
{
    for (auto &value : p)
    {
        value = std::abs(value);
    }
    return p;
}

} // namespace geometry
} // namespace bitsim

/// @cond
// Structured bindings: auto [x, y] = p. Not documentation: Doxygen cannot place them
template <int spacedim, typename T>
struct std::tuple_size<bitsim::geometry::GeomPoint<spacedim, T>>
    : std::integral_constant<std::size_t, spacedim>
{
};

template <std::size_t I, int spacedim, typename T>
struct std::tuple_element<I, bitsim::geometry::GeomPoint<spacedim, T>>
{
    using type = T;
};

/// @endcond

#endif // BITSIM_GEOMETRY_GEOM_POINT_H
