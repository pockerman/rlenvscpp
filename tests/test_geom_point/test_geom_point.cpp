#include "bitsim/geometry/geom_point.h"

#include <gtest/gtest.h>

#include <array>
#include <map>
#include <sstream>
#include <stdexcept>
#include <type_traits>
#include <vector>

namespace
{
using bitsim::real_t;
using Point = bitsim::geometry::GeomPoint<2>;
using Point3 = bitsim::geometry::GeomPoint<3>;
} // namespace

TEST(TestGeomPoint, IsAValueTheSizeOfItsCoordinates)
{
    static_assert(sizeof(Point) == 2 * sizeof(real_t));
    static_assert(std::is_trivially_copyable_v<Point>);
    static_assert(Point::size() == 2 && Point3::dimension == 3);
}

TEST(TestGeomPoint, IsMadeFromValuesOrAnArray)
{
    const Point p{1.0, 2.0};
    EXPECT_DOUBLE_EQ(p.x(), 1.0);
    EXPECT_DOUBLE_EQ(p.y(), 2.0);
    EXPECT_EQ(Point(std::array<real_t, 2>{3.0, 4.0}), (Point{3.0, 4.0}));
    EXPECT_EQ(Point(), (Point{0.0, 0.0}));
    EXPECT_EQ(Point(5.0), (Point{5.0, 5.0}));
    EXPECT_EQ(Point(std::vector<real_t>{7.0, 8.0, 9.0}), (Point{7.0, 8.0}));
    EXPECT_THROW((Point{1.0, 2.0, 3.0}), std::logic_error);

    Point3 q{1.0, 2.0, 3.0};
    q.z() = 4.0;
    EXPECT_DOUBLE_EQ(q[2], 4.0);
}

TEST(TestGeomPoint, ReadsLikeAnArray)
{
    Point p{3.0, 4.0};
    const auto [x, y] = p;
    EXPECT_DOUBLE_EQ(x, 3.0);
    EXPECT_DOUBLE_EQ(y, 4.0);

    auto &[px, py] = p;
    px = 6.0;
    EXPECT_DOUBLE_EQ(p[0], 6.0);

    real_t sum = 0.0;
    for (const auto value : p)
    {
        sum += value;
    }
    EXPECT_DOUBLE_EQ(sum, 10.0);
    EXPECT_EQ(p.coordinates(), (std::array<real_t, 2>{6.0, 4.0}));
}

TEST(TestGeomPoint, HasTheArithmeticOfVectors)
{
    const Point a{1.0, 2.0};
    const Point b{4.0, 6.0};
    EXPECT_EQ(a + b, (Point{5.0, 8.0}));
    EXPECT_EQ(b - a, (Point{3.0, 4.0}));
    EXPECT_EQ(-a, (Point{-1.0, -2.0}));
    EXPECT_EQ(2.0 * a, (Point{2.0, 4.0}));
    EXPECT_EQ(a * 2.0, (Point{2.0, 4.0}));
    EXPECT_EQ(b / 2.0, (Point{2.0, 3.0}));
    EXPECT_DOUBLE_EQ(a.distance(b), 5.0);
    EXPECT_DOUBLE_EQ((b - a).L2_norm(), 5.0);
    EXPECT_DOUBLE_EQ(a.dot(b), 16.0);
    EXPECT_DOUBLE_EQ(b.square_sum(), 52.0);
    EXPECT_DOUBLE_EQ(b.max(), 6.0);
    EXPECT_DOUBLE_EQ(b.min(), 4.0);

    Point c = a;
    c.add_scaled(b, 0.5);
    EXPECT_EQ(c, (Point{3.0, 5.0}));
    c.scale(std::vector<real_t>{2.0, -1.0});
    EXPECT_EQ(c, (Point{6.0, -5.0}));
    EXPECT_EQ(bitsim::geometry::scale(a, std::vector<real_t>{3.0, 0.5}), (Point{3.0, 1.0}));
    EXPECT_EQ(bitsim::geometry::scale(a, 3.0), (Point{3.0, 6.0}));
    EXPECT_EQ(bitsim::geometry::abs(Point{-1.0, 2.0}), (Point{1.0, 2.0}));
    c.zero();
    EXPECT_EQ(c, Point());
}

TEST(TestGeomPoint, OrdersLexicographically)
{
    EXPECT_LT((Point{1.0, 5.0}), (Point{2.0, 0.0}));
    EXPECT_LT((Point{1.0, 0.0}), (Point{1.0, 5.0}));
    EXPECT_NE((Point{1.0, 0.0}), (Point{1.0, 5.0}));

    std::map<Point, int> keyed{{Point{2.0, 0.0}, 2}, {Point{1.0, 5.0}, 1}};
    EXPECT_EQ(keyed.begin()->second, 1);
}

TEST(TestGeomPoint, Prints)
{
    std::ostringstream out;
    out << Point{1.5, -2.0};
    EXPECT_EQ(out.str(), "( 1.5,-2 )");
    EXPECT_EQ((Point{1.0, 2.0}).to_string(), "1.000000,2.000000");
}
