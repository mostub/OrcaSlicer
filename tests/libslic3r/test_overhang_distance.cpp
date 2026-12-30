#include <catch2/catch_message.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <catch2/matchers/catch_matchers.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include "libslic3r/BoundingBox.hpp"
#include "libslic3r/ClipperUtils.hpp"
#include "libslic3r/ExPolygon.hpp"
#include "libslic3r/OverhangDistance.hpp"
#include "libslic3r/Point.hpp"
#include "libslic3r/Polygon.hpp"
#include "libslic3r/libslic3r.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <utility>
#include <vector>

using namespace Slic3r;
using Catch::Matchers::WithinAbs;

namespace {

constexpr double distance = 0.8;

Polygon rectangle(double x0, double y0, double x1, double y1)
{
    return Polygon{Point::new_scale(x0, y0), Point::new_scale(x1, y0), Point::new_scale(x1, y1), Point::new_scale(x0, y1)};
}

ExPolygon box(double x0, double y0, double x1, double y1) { return ExPolygon(rectangle(x0, y0, x1, y1)); }

ExPolygon box_with_hole(double x0, double y0, double x1, double y1, Polygon hole)
{
    ExPolygon out = box(x0, y0, x1, y1);
    hole.make_clockwise();
    out.holes.emplace_back(std::move(hole));
    return out;
}

} // namespace

TEST_CASE("A layer is cut the overhang distance outside of the layer below", "[OverhangDistance]")
{
    const ExPolygons limited = OverhangDistance::limit({box(0., 0., 30., 10.)}, {box(0., 0., 10., 10.)}, distance);
    REQUIRE(limited.size() == 1);
    const BoundingBox bounds = get_extents(limited);
    CHECK_THAT(unscaled(bounds.max.x()), WithinAbs(10. + distance, 1e-5));
    CHECK_THAT(unscaled(bounds.min.x()), WithinAbs(0., 1e-5));
    CHECK_THAT(unscaled(bounds.max.y()), WithinAbs(10., 1e-5));
}

TEST_CASE("The limit around a corner is an arc whose corners lie on the circle", "[OverhangDistance]")
{
    const ExPolygons limited = OverhangDistance::limit({box(-20., -20., 20., 20.)}, {box(-10., -10., 0., 0.)}, distance);
    REQUIRE(limited.size() == 1);
    // The corners of the arc around the corner at the origin.
    std::vector<Vec2d> arc;
    for (const Point &point : limited.front().contour.points)
        if (const Vec2d position = unscaled(point); position.x() > -1e-5 && position.y() > -1e-5)
            arc.emplace_back(position);
    CHECK(arc.size() == 14);
    for (size_t i = 0; i < arc.size(); ++i) {
        CHECK_THAT(arc[i].norm(), WithinAbs(distance, 1e-5));
        if (i > 0) {
            const double middle = (0.5 * (arc[i - 1] + arc[i])).norm();
            CHECK(middle >= distance - OverhangDistance::max_deviation);
            CHECK(middle <= distance);
        }
    }
}

TEST_CASE("Many layers in a row keep their arcs within the tolerance without piling up points", "[OverhangDistance]")
{
    ExPolygons below{box(-1., -1., 1., 1.)};
    size_t     most_points = 0;
    double     longest     = 0.;
    double     shortest    = std::numeric_limits<double>::max();
    const ExPolygons model{box(-200., -200., 200., 200.)};
    for (int layer = 0; layer < 100; ++layer) {
        ExPolygons limited = OverhangDistance::limit(model, below, distance);
        REQUIRE(limited.size() == 1);
        most_points = std::max(most_points, limited.front().contour.points.size());
        // The middle of each edge, where the polygon is furthest inside, measured to the layer below.
        for (const Line &line : limited.front().contour.lines()) {
            for (const Point &point : {line.a, Point((line.a + line.b) / 2)}) {
                const double reach = unscaled((below.front().contour.point_projection(point) - point).cast<double>().norm());
                longest  = std::max(longest, reach);
                shortest = std::min(shortest, reach);
            }
        }
        below = std::move(limited);
    }
    CHECK(longest <= distance + 1e-5);
    CHECK(shortest >= distance - OverhangDistance::max_deviation - 1e-5);
    // A circle of 80 mm with chords 0.0015 mm off takes about 500.
    CHECK(most_points < 1500);
}

TEST_CASE("A hole closes by the overhang distance per layer", "[OverhangDistance]")
{
    const ExPolygons limited = OverhangDistance::limit({box(0., 0., 30., 30.)}, {box_with_hole(0., 0., 30., 30., rectangle(10., 10., 20., 20.))}, distance);
    REQUIRE(limited.size() == 1);
    REQUIRE(limited.front().holes.size() == 1);
    const BoundingBox hole = get_extents(limited.front().holes.front());
    CHECK_THAT(unscaled(hole.min.x()), WithinAbs(10. + distance, 1e-5));
    CHECK_THAT(unscaled(hole.max.x()), WithinAbs(20. - distance, 1e-5));
}

TEST_CASE("Layers that stay within the overhang distance are returned as they are", "[OverhangDistance]")
{
    // The same, smaller, growing by less than the distance, and with a hole that grows.
    const ExPolygon  below = box_with_hole(0., 0., 30., 30., rectangle(10., 10., 20., 20.));
    const ExPolygon  layer = GENERATE_COPY(below, box_with_hole(1., 1., 29., 29., rectangle(9., 9., 21., 21.)),
                                           box_with_hole(-0.5, -0.5, 30.5, 30.5, rectangle(10.5, 10.5, 19.5, 19.5)));
    const ExPolygons outline{layer};
    CHECK(OverhangDistance::limit(outline, {below}, distance) == outline);
}

TEST_CASE("Only the islands that stick out are cut", "[OverhangDistance]")
{
    const ExPolygon  kept = box(50., 0., 60.5, 10.);
    const ExPolygons limited = OverhangDistance::limit({box(0., 0., 30., 10.), kept}, {box(0., 0., 10., 10.), box(50., 0., 60., 10.)}, distance);
    REQUIRE(limited.size() == 2);
    CHECK(limited.back() == kept);
    CHECK_THAT(unscaled(get_extents(limited.front()).max.x()), WithinAbs(10. + distance, 1e-5));
}

TEST_CASE("Islands that do not lie on the layer below are dropped", "[OverhangDistance]")
{
    // Beyond the distance, within it, and only touching.
    const double     gap = GENERATE(5., 0.3, 0.);
    const ExPolygon  body = box(0., 0., 10., 10.);
    CAPTURE(gap);
    const ExPolygons limited = OverhangDistance::limit({body, box(10. + gap, 0., 20., 10.)}, {body}, distance);
    REQUIRE(limited.size() == 1);
    CHECK(limited.front() == body);
}

TEST_CASE("Nothing is printed over an empty layer", "[OverhangDistance]")
{
    CHECK(OverhangDistance::limit({box(0., 0., 10., 10.)}, {}, distance).empty());
    CHECK(OverhangDistance::limit({}, {box(0., 0., 10., 10.)}, distance).empty());
}

TEST_CASE("Splinters of the cut are dropped and thin islands of the model stay", "[OverhangDistance]")
{
    const ExPolygons below{box(0., 0., 10., 10.)};
    // It lies on the layer below by 0.05 mm, in a length of 5 mm, and is thinner than the least width where the distance ends.
    const ExPolygons splinter = OverhangDistance::limit({ExPolygon(Polygon{Point::new_scale(9.95, 2.), Point::new_scale(40., 2.), Point::new_scale(40., 2.08), Point::new_scale(9.95, 2.08)})},
                                                        below, distance);
    CHECK(splinter.empty());
    const ExPolygons thin{box(9.5, 2., 10.5, 2.08)};
    CHECK(OverhangDistance::limit(thin, below, distance) == thin);
}

TEST_CASE("An overhang distance of 0 allows no overhang at all", "[OverhangDistance]")
{
    const ExPolygons limited = OverhangDistance::limit({box(0., 0., 30., 10.)}, {box(0., 0., 10., 10.)}, 0.);
    CHECK_THAT(unscaled(get_extents(limited).max.x()), WithinAbs(10., 1e-5));
}

TEST_CASE("The slices of a region are cut to the outline of the layer", "[OverhangDistance]")
{
    const ExPolygon  inside = box(0., 0., 5., 10.);
    const ExPolygons clipped = OverhangDistance::clip({inside, box(5., 0., 30., 10.), box(40., 0., 50., 10.)}, {box(0., 0., 10.8, 10.)});
    REQUIRE(clipped.size() == 2);
    CHECK(clipped.front() == inside);
    CHECK_THAT(unscaled(get_extents(clipped.back()).max.x()), WithinAbs(10.8, 1e-5));
}
