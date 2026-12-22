#include <catch2/catch_message.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <catch2/matchers/catch_matchers.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include "libslic3r/BoundingBox.hpp"
#include "libslic3r/ExPolygon.hpp"
#include "libslic3r/Point.hpp"
#include "libslic3r/Polygon.hpp"
#include "libslic3r/PrintConfig.hpp"
#include "libslic3r/SlopeCompensation.hpp"
#include "libslic3r/WallLean.hpp"
#include "libslic3r/libslic3r.h"

#include <algorithm>
#include <cmath>
#include <utility>
#include <vector>

using namespace Slic3r;
using Catch::Matchers::WithinAbs;

namespace {

constexpr double layer_height = 2.;

SlopeCompensation compensation(std::vector<double> outward, std::vector<double> inward)
{
    SlopeCompensation out;
    std::copy(outward.begin(), outward.end(), out.outward.begin());
    std::copy(inward.begin(), inward.end(), out.inward.begin());
    return out;
}

Polygon rectangle(double x0, double y0, double x1, double y1)
{
    return Polygon{Point::new_scale(x0, y0), Point::new_scale(x1, y0), Point::new_scale(x1, y1), Point::new_scale(x0, y1)};
}

ExPolygon with_hole(Polygon contour, Polygon hole)
{
    hole.make_clockwise();
    ExPolygon out(std::move(contour));
    out.holes.emplace_back(std::move(hole));
    return out;
}

ExPolygons compensated(const ExPolygon &layer, const ExPolygon &below, const SlopeCompensation &values)
{
    return compensate_slopes({layer}, WallLean::Outline(to_unscaled_linesf3(ExPolygons{below})), layer_height, values);
}

// Left, bottom, right and top of a polygon, in mm.
std::vector<double> sides(const Polygon &polygon)
{
    const BoundingBox box = get_extents(polygon);
    return {unscaled(box.min.x()), unscaled(box.min.y()), unscaled(box.max.x()), unscaled(box.max.y())};
}

void check_sides(const Polygon &polygon, const std::vector<double> &expected)
{
    const std::vector<double> actual = sides(polygon);
    for (size_t i = 0; i < 4; ++i) {
        CAPTURE(i);
        CHECK_THAT(actual[i], WithinAbs(expected[i], 0.003));
    }
}

double area_mm2(const ExPolygons &expolygons) { return area(expolygons) * SCALING_FACTOR * SCALING_FACTOR; }

} // namespace

TEST_CASE("The compensation blends between the thresholds of the slope and holds past the last", "[SlopeCompensation]")
{
    const SlopeCompensation values = compensation({0.1, 0.2, -0.1, 0.4}, {-0.2, 0.3});
    // Outward leans are negative.
    const auto [lean, expected] = GENERATE(table<double, double>({
        {0., 0.}, {0.05, 0.}, {-0.05, 0.}, {-0.15, 0.05}, {-0.25, 0.1}, {-0.625, 0.15}, {-1., 0.2}, {-1.375, 0.05}, {-1.75, -0.1},
        {-2.125, 0.15}, {-2.5, 0.4}, {-3., 0.4}, {-100., 0.4}, {0.15, -0.1}, {0.25, -0.2}, {0.625, 0.05}, {1., 0.3}, {5., 0.3}}));
    CAPTURE(lean);
    CHECK_THAT(values.at(lean), WithinAbs(expected, 1e-6));
}

TEST_CASE("The compensation by slope takes at most 1mm from the settings and is off at 0", "[SlopeCompensation]")
{
    PrintObjectConfig config;
    CHECK_FALSE(SlopeCompensation(config).enabled());
    CHECK(SlopeCompensation(config).max_growth() == 0.);
    config.xy_slope_compensation_100.value        = 3.;
    config.xy_slope_compensation_inward_25.value  = -3.;
    const SlopeCompensation values(config);
    CHECK(values.enabled());
    CHECK(values.outward[1] == 1.);
    CHECK(values.inward[0] == -1.);
    CHECK(values.max_growth() == 1.);
}

TEST_CASE("Vertical walls do not move by the compensation by slope", "[SlopeCompensation]")
{
    const SlopeCompensation values = compensation({1., 1., 1., 1.}, {-1., -1.});
    const ExPolygon below = with_hole(rectangle(0, 0, 40, 30), rectangle(10, 10, 20, 20));
    // Up to 5% of the layer height counts as vertical.
    const double off = GENERATE(0., 0.09, -0.09);
    const ExPolygon layer = with_hole(rectangle(0, off, 40, 30), rectangle(10, 10, 20, 20));
    CHECK(compensated(layer, below, values) == ExPolygons{layer});
    // Nor without a layer below to measure against.
    CHECK(compensate_slopes({layer}, WallLean::Outline(Linesf3{}), layer_height, values) == ExPolygons{layer});
}

TEST_CASE("Only the sloped wall moves, and its vertical neighbours stay in their planes", "[SlopeCompensation]")
{
    // The bottom side leans out (negative) or in by a share of the layer height.
    const auto [lean, value] = GENERATE(table<double, double>({{-1., 0.1}, {-1., -0.1}, {-0.25, 0.3}, {1., 0.1}, {1., -0.1}, {3., -0.4}}));
    CAPTURE(lean, value);
    const ExPolygon layer(rectangle(0, 0, 40, 30));
    const ExPolygon below(rectangle(0, -lean * layer_height, 40, 30));
    const ExPolygons moved = compensated(layer, below, compensation({value, value, value, value}, {value, value}));
    REQUIRE(moved.size() == 1);
    check_sides(moved.front().contour, {0, -value, 40, 30});
    CHECK_THAT(area_mm2(moved), WithinAbs(40. * (30. + value), 0.05));
    CHECK(moved.front().contour.points.size() == 4);
}

TEST_CASE("Sloped walls meet at a corner, with outward and inward leans of opposite signs", "[SlopeCompensation]")
{
    // The bottom leans out and moves out by 0.3mm; the left side leans in and moves into the material by 0.2mm.
    const ExPolygon layer(rectangle(0, 0, 40, 30));
    const ExPolygon below(rectangle(-2, 2, 40, 30));
    const ExPolygons moved = compensated(layer, below, compensation({0.3, 0.3, 0.3, 0.3}, {-0.2, -0.2}));
    REQUIRE(moved.size() == 1);
    check_sides(moved.front().contour, {0.2, -0.3, 40, 30});
    CHECK_THAT(area_mm2(moved), WithinAbs(39.8 * 30.3, 0.1));
}

TEST_CASE("A positive compensation moves the sloped wall of a hole into the hole", "[SlopeCompensation]")
{
    // The hole narrows on its left side, which so overhangs the hole below, or widens there, which leans inward.
    const auto [below_left, value] = GENERATE(table<double, double>({{8., 0.2}, {8., -0.2}, {12., 0.2}, {12., -0.2}}));
    CAPTURE(below_left, value);
    const ExPolygon layer = with_hole(rectangle(0, 0, 40, 30), rectangle(10, 10, 20, 20));
    const ExPolygon below = with_hole(rectangle(0, 0, 40, 30), rectangle(below_left, 10, 20, 20));
    const ExPolygons moved = compensated(layer, below, compensation({value, value, value, value}, {value, value}));
    REQUIRE(moved.size() == 1);
    REQUIRE(moved.front().holes.size() == 1);
    check_sides(moved.front().contour, {0, 0, 40, 30});
    check_sides(moved.front().holes.front(), {10 + value, 10, 20, 20});
}

TEST_CASE("The faces of a thin leaning web move on their own", "[SlopeCompensation]")
{
    // A 4mm web moves by 1.9mm per layer: its top side leans in, its bottom side overhangs.
    const ExPolygon layer(rectangle(0, 0, 60, 4));
    const ExPolygon below(rectangle(0, 1.9, 60, 5.9));
    // One face each, and both.
    const auto [outward, inward] = GENERATE(table<double, double>({{0.2, 0.}, {0., 0.2}, {0.2, -0.2}, {-1., -1.}}));
    CAPTURE(outward, inward);
    const ExPolygons moved = compensated(layer, below, compensation({outward, outward, outward, outward}, {inward, inward}));
    REQUIRE(moved.size() == 1);
    // At a lean of 0.95 between equal values.
    check_sides(moved.front().contour, {0, -outward, 60, 4 + inward});
}

TEST_CASE("A web that moves further than it is wide disappears", "[SlopeCompensation]")
{
    const ExPolygon layer(rectangle(0, 0, 60, 1.5));
    const ExPolygon below(rectangle(0, 1, 60, 2.5));
    CHECK(area_mm2(compensated(layer, below, compensation({-1., -1., -1., -1.}, {-1., -1.}))) < 0.01);
}

TEST_CASE("A vertical wall over a wider layer moves by the compensation of a full inward lean", "[SlopeCompensation]")
{
    // The ledge below spans x = 10 to 30 only.
    const ExPolygon layer(rectangle(0, 0, 40, 30));
    ExPolygon below(Polygon{Point::new_scale(0, 0), Point::new_scale(10, 0), Point::new_scale(10, -8), Point::new_scale(30, -8),
                            Point::new_scale(30, 0), Point::new_scale(40, 0), Point::new_scale(40, 30), Point::new_scale(0, 30)});
    const ExPolygons moved = compensated(layer, below, compensation({0., 0., 0., 0.}, {0.2, 0.2}));
    REQUIRE(moved.size() == 1);
    check_sides(moved.front().contour, {0, -0.2, 40, 30});
    // Over the length of the ledge, but not along the rest of the wall.
    CHECK_THAT(area_mm2(moved), WithinAbs(40. * 30. + 20. * 0.2, 0.3));
}

TEST_CASE("A cone moves evenly by the compensation of its slope", "[SlopeCompensation]")
{
    const int  facets = GENERATE(24, 90, 360);
    const bool hole   = GENERATE(false, true);
    CAPTURE(facets, hole);
    auto circle = [facets](double radius) {
        Polygon out;
        for (int i = 0; i < facets; ++i)
            out.points.emplace_back(Point::new_scale(50. + radius * std::cos(2. * PI * i / facets), 50. + radius * std::sin(2. * PI * i / facets)));
        return out;
    };
    // A solid cone that narrows upwards, or a hole that widens upwards: both lean in by the layer height.
    const ExPolygon layer = hole ? with_hole(rectangle(0, 0, 100, 100), circle(20.)) : ExPolygon(circle(20.));
    const ExPolygon below = hole ? with_hole(rectangle(0, 0, 100, 100), circle(18.)) : ExPolygon(circle(22.));
    const ExPolygons moved = compensated(layer, below, compensation({0., 0., 0., 0.}, {0.2, 0.2}));
    REQUIRE(moved.size() == 1);
    REQUIRE(moved.front().holes.size() == (hole ? 1 : 0));
    const Polygon &moved_circle = hole ? moved.front().holes.front() : moved.front().contour;
    for (const Point &point : moved_circle.points) {
        const double radius = (unscaled(point) - Vec2d(50., 50.)).norm();
        CHECK_THAT(radius, WithinAbs(hole ? 19.8 : 20.2, 0.01));
    }
}
