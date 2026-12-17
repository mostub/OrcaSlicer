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

// Line width 1 mm at 50 % overlap: outer lines 0.5 mm apart, inner lines 0.9 mm apart. Two outer lines need 1.5 mm.
static constexpr WallSpacings spacings_1mm_50{ 1.0, 0.5, 0.5, 0.9 };

TEST_CASE("A wall narrower than one line keeps one line and its width", "[OuterWallOverlap]")
{
    // A wall exactly one line wide holds its line.
    const double model_width = GENERATE(0.8, 1.0);
    const int    loops       = GENERATE(1, 2, 3);
    CAPTURE(model_width, loops);
    const WallCrossSection cs = wall_cross_section(model_width, loops, spacings_1mm_50);
    CHECK(cs.lines == 1);
    CHECK_THAT(cs.width, WithinAbs(model_width, 1e-9));
}

TEST_CASE("Two outer walls short of room move outwards by half the shortfall each", "[OuterWallOverlap]")
{
    // 1.3 mm: 0.2 mm short of 1.5 mm, the wall grows to 1.5 mm. Just over one line width: grows to 1.5 mm.
    // 1.5 mm with two walls a side: the outer lines just fit, no room for an inner line between them.
    const auto [model_width, loops] = GENERATE(table<double, int>({ { 1.3, 1 }, { 1.3, 2 }, { 1.0 + 1e-6, 1 }, { 1.0 + 1e-6, 3 }, { 1.5, 2 } }));
    CAPTURE(model_width, loops);
    const WallCrossSection cs = wall_cross_section(model_width, loops, spacings_1mm_50);
    CHECK(cs.lines == 2);
    CHECK_THAT(cs.width, WithinAbs(1.5, 1e-9));
}

TEST_CASE("An inner wall in the middle moves the outer walls beside it outwards", "[OuterWallOverlap]")
{
    // Past 1.5 mm there is room for an inner line in the middle, 0.5 mm from both outer lines: 2.0 mm across. At
    // 2.0 mm the three lines just fit side by side.
    const double model_width = GENERATE(1.5 + 1e-6, 1.8, 2.0);
    CAPTURE(model_width);
    const WallCrossSection cs = wall_cross_section(model_width, 2, spacings_1mm_50);
    CHECK(cs.lines == 3);
    CHECK_THAT(cs.width, WithinAbs(2.0, 1e-9));
}

TEST_CASE("Two inner walls short of room move outwards by half the shortfall each", "[OuterWallOverlap]")
{
    // Past 2.0 mm, inner lines 1 mm in from each side, 0.9 mm apart: 2.9 mm. 2.6 mm is 0.3 mm short.
    const double model_width = GENERATE(2.0 + 1e-6, 2.6);
    CAPTURE(model_width);
    const WallCrossSection cs = wall_cross_section(model_width, 2, spacings_1mm_50);
    CHECK(cs.lines == 4);
    CHECK_THAT(cs.width, WithinAbs(2.9, 1e-9));
}

TEST_CASE("A wall with room for all its lines keeps its width", "[OuterWallOverlap]")
{
    const auto [model_width, loops, lines] = GENERATE(table<double, int, int>({ { 2.0, 1, 2 }, { 3.0, 2, 4 }, { 5.0, 3, 6 } }));
    CAPTURE(model_width, loops);
    const WallCrossSection cs = wall_cross_section(model_width, loops, spacings_1mm_50);
    CHECK(cs.lines == lines);
    CHECK_THAT(cs.width, WithinAbs(model_width, 1e-9));
}

TEST_CASE("A wall within the fit tolerance of the border counts as holding the fewer lines", "[OuterWallOverlap]")
{
    // 0.01 mm of tolerance: up to 1.01 mm one line, up to 2.01 mm one inner line in the middle at two walls a side.
    WallSpacings spacings = spacings_1mm_50;
    spacings.tolerance    = outer_wall_fit_tolerance;
    const auto [model_width, loops, lines, width] = GENERATE(table<double, int, int, double>({
        { 1.005, 1, 1, 1.005 }, { 1.02, 1, 2, 1.5 }, { 2.005, 2, 3, 2.005 }, { 2.02, 2, 4, 2.9 } }));
    CAPTURE(model_width, loops);
    const WallCrossSection cs = wall_cross_section(model_width, loops, spacings);
    CHECK(cs.lines == lines);
    CHECK_THAT(cs.width, WithinAbs(width, 1e-9));
}
