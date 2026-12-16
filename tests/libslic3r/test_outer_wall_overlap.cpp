#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include "libslic3r/OuterWallOverlap.hpp"

using namespace Slic3r;
using Catch::Matchers::WithinAbs;

// A line width of 1 mm: the centerlines lie one width minus the overlap apart, 1 mm at 0 %, 0.1 mm at 90 % and
// 0 mm at 100 %, where the lines are on top of each other.
TEST_CASE("The outer wall spacing is the line width less the overlap", "[OuterWallOverlap]")
{
    const auto [overlap, spacing] = GENERATE(table<double, double>({ { 0.0, 1.0 }, { 0.9, 0.1 }, { 1.0, 0.0 } }));
    CAPTURE(overlap);
    CHECK_THAT(outer_wall_spacing(1.0, 1.0, overlap), WithinAbs(spacing, 1e-9));
}

TEST_CASE("The outer wall spacing of lines of different widths uses their mean width", "[OuterWallOverlap]")
{
    // 0.42 mm outer and 0.45 mm inner line: mean 0.435 mm, the spacing of the former precise wall at 0 %.
    CHECK_THAT(outer_wall_spacing(0.42, 0.45, 0.0), WithinAbs(0.435, 1e-9));
    CHECK_THAT(outer_wall_spacing(0.42, 0.45, 0.5), WithinAbs(0.2175, 1e-9));
}

TEST_CASE("The outer wall overlap is held between 0 and 100 percent", "[OuterWallOverlap]")
{
    CHECK_THAT(outer_wall_spacing(1.0, 1.0, -0.5), WithinAbs(1.0, 1e-9));
    CHECK_THAT(outer_wall_spacing(1.0, 1.0, 1.5), WithinAbs(0.0, 1e-9));
}

// Both lines together span the line width plus the spacing: 2 mm at 0 %, 1.5 mm at 50 % and 1.1 mm at 90 %.
TEST_CASE("Two lines need the line width times two less the overlap", "[OuterWallOverlap]")
{
    const auto [overlap, min_width] = GENERATE(table<double, double>({ { 0.0, 2.0 }, { 0.5, 1.5 }, { 0.9, 1.1 }, { 1.0, 1.0 } }));
    CAPTURE(overlap);
    CHECK_THAT(outer_wall_min_width(1.0, overlap), WithinAbs(min_width, 1e-9));
    CHECK_THAT(outer_wall_min_width(1.0, overlap), WithinAbs(1.0 + outer_wall_spacing(1.0, 1.0, overlap), 1e-9));
}
