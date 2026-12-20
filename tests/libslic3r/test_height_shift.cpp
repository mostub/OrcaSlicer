#include <catch2/catch_message.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <catch2/matchers/catch_matchers.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include "libslic3r/ExtrusionEntity.hpp"
#include "libslic3r/GCode/HeightShift.hpp"
#include "libslic3r/Line.hpp"
#include "libslic3r/Point.hpp"
#include "libslic3r/Polyline.hpp"
#include "libslic3r/libslic3r.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <initializer_list>
#include <utility>
#include <vector>

using namespace Slic3r;
using Catch::Matchers::WithinAbs;

namespace {

// Walls 0.15 mm below the layer height, raised sections 0.10 mm: ramps 0.05 mm high and 1 mm long.
const HeightShift shift{ 0.15, 0.10 };

ExtrusionPaths wall(std::initializer_list<std::pair<double, double>> points)
{
    ExtrusionPath path(erExternalPerimeter, 0.02, 0.4f, 0.2f);
    for (const auto &[x, y] : points)
        path.polyline.points.push_back(Point3::new_scale(x, y, 0.));
    return { path };
}

Lines printed_line(double x0, double y0, double x1, double y1)
{
    return { Line(Point::new_scale(x0, y0), Point::new_scale(x1, y1)) };
}

double x_of(const Point3 &p) { return unscale<double>(p.x()); }
double z_of(const Point3 &p) { return unscale<double>(p.z()); }

} // namespace

TEST_CASE("A wall away from the walls printed before it stays flat on the wall level", "[HeightShift]")
{
    ExtrusionPaths paths = wall({ { 0., 0. }, { 20., 0. } });
    const ExtrusionPaths before = paths;
    CHECK_FALSE(raise_overlapping_sections(paths, false, shift, printed_line(0., 1., 20., 1.)));
    CHECK(paths.front().polyline.points == before.front().polyline.points);
    CHECK_FALSE(paths.front().z_contoured);
}

TEST_CASE("An overlapping section rises with full ramps outside it", "[HeightShift]")
{
    // The wall runs within 0.1 mm of a wall printed before it from x = 8 to 12: it overlaps where its centre is
    // within half its width, 0.2 mm, of that wall, from about 7.83 to 12.17.
    ExtrusionPaths paths = wall({ { 0., 0. }, { 20., 0. } });
    REQUIRE(raise_overlapping_sections(paths, false, shift, printed_line(8., 0.1, 12., 0.1)));
    const ExtrusionPath &path = paths.front();
    CHECK(path.z_contoured);
    const Points3 &points = path.polyline.points;
    CHECK_THAT(z_of(points.front()), WithinAbs(-0.15, 1e-6));
    CHECK_THAT(z_of(points.back()), WithinAbs(-0.15, 1e-6));

    double first_raised = 1e9, last_raised = -1e9, ramp_start = -1., ramp_end = -1.;
    size_t on_ramps = 0;
    for (size_t i = 0; i < points.size(); ++i) {
        const double z = z_of(points[i]);
        CHECK(z >= -0.15 - 1e-6);
        CHECK(z <= -0.10 + 1e-6);
        if (std::abs(z + 0.10) < 1e-6) {
            first_raised = std::min(first_raised, x_of(points[i]));
            last_raised  = std::max(last_raised, x_of(points[i]));
        } else if (z > -0.15 + 1e-6)
            ++on_ramps;
        if (i > 0) {
            // The ramp keeps its slope of 1 : 20 and is never steeper.
            const double dx = x_of(points[i]) - x_of(points[i - 1]);
            const double dz = z - z_of(points[i - 1]);
            CHECK(std::abs(dz) <= 0.05 * dx + 1e-5);
            if (dz > 1e-6 && ramp_start < 0.)
                ramp_start = x_of(points[i - 1]);
            if (dz < -1e-6)
                ramp_end = x_of(points[i]);
        }
    }
    // The section is raised all along, the ramp up ends where it starts, the ramp down starts where it ends.
    CHECK_THAT(first_raised, WithinAbs(7.83, 0.1));
    CHECK_THAT(last_raised, WithinAbs(12.17, 0.1));
    CHECK_THAT(ramp_start, WithinAbs(first_raised - 1., 1e-3));
    CHECK_THAT(ramp_end, WithinAbs(last_raised + 1., 1e-3));
    // Five pieces a ramp: four points between its ends.
    CHECK(on_ramps == 8);
}

TEST_CASE("A wall shorter than two ramps stays on the wall level", "[HeightShift]")
{
    ExtrusionPaths paths = wall({ { 0., 0. }, { 1.8, 0. } });
    CHECK_FALSE(raise_overlapping_sections(paths, false, shift, printed_line(0., 0., 1.8, 0.)));
}

TEST_CASE("A loop that overlaps all round is raised everywhere", "[HeightShift]")
{
    ExtrusionPaths paths = wall({ { 0., 0. }, { 10., 0. }, { 10., 10. }, { 0., 10. }, { 0., 0. } });
    Lines          printed;
    append_printed_lines(paths, printed);
    REQUIRE(raise_overlapping_sections(paths, true, shift, printed));
    for (const Point3 &p : paths.front().polyline.points)
        CHECK_THAT(z_of(p), WithinAbs(-0.10, 1e-6));
}

TEST_CASE("An open wall without room for a ramp before its section starts raised", "[HeightShift]")
{
    ExtrusionPaths paths = wall({ { 0., 0. }, { 20., 0. } });
    REQUIRE(raise_overlapping_sections(paths, false, shift, printed_line(0.5, 0., 3., 0.)));
    CHECK_THAT(z_of(paths.front().polyline.points.front()), WithinAbs(-0.10, 1e-6));
    CHECK_THAT(z_of(paths.front().polyline.points.back()), WithinAbs(-0.15, 1e-6));
}

TEST_CASE("Sections closer than two ramps merge", "[HeightShift]")
{
    ExtrusionPaths paths = wall({ { 0., 0. }, { 20., 0. } });
    Lines          printed = printed_line(5., 0., 6., 0.);
    printed.emplace_back(Point::new_scale(7., 0.), Point::new_scale(8., 0.));
    REQUIRE(raise_overlapping_sections(paths, false, shift, printed));
    // Between the two the wall stays up instead of going down and up again.
    for (const Point3 &p : paths.front().polyline.points)
        if (x_of(p) > 5.5 && x_of(p) < 7.5)
            CHECK_THAT(z_of(p), WithinAbs(-0.10, 1e-6));
    size_t downs = 0;
    const Points3 &points = paths.front().polyline.points;
    for (size_t i = 1; i < points.size(); ++i)
        if (z_of(points[i]) < z_of(points[i - 1]) - 1e-6 && (i + 1 == points.size() || z_of(points[i + 1]) >= z_of(points[i]) - 1e-6))
            ++downs;
    CHECK(downs == 1);
}

TEST_CASE("A wall that comes back over itself raises its second pass", "[HeightShift]")
{
    // A hairpin: out along y = 0 and back along y = 0.1, over the first pass.
    ExtrusionPaths paths = wall({ { 0., 0. }, { 10., 0. }, { 10., 0.1 }, { 0., 0.1 } });
    REQUIRE(raise_overlapping_sections(paths, false, shift, {}));
    const Points3 &points = paths.front().polyline.points;
    CHECK_THAT(z_of(points.front()), WithinAbs(-0.15, 1e-6));
    // The way back overlaps up to its end, which leaves no room for a ramp down: it ends raised.
    CHECK_THAT(z_of(points.back()), WithinAbs(-0.10, 1e-6));
    for (const Point3 &p : points)
        if (unscale<double>(p.y()) < 0.05 && x_of(p) < 8.)
            CHECK_THAT(z_of(p), WithinAbs(-0.15, 1e-6));
}

TEST_CASE("The extra round lays a wall flat with the share of its extrusion it lay below the layer height", "[HeightShift]")
{
    // Layer height 0.2 mm: the wall level lies 75% of it below, the overlap level 50%.
    ExtrusionPaths flat = wall({ { 0., 0. }, { 20., 0. } });
    const ExtrusionPaths flat_round = top_round_paths(flat, shift, 0.2);
    REQUIRE(flat_round.size() == 1);
    CHECK_THAT(flat_round.front().mm3_per_mm, WithinAbs(0.02 * 0.75, 1e-9));

    ExtrusionPaths raised = wall({ { 0., 0. }, { 20., 0. } });
    REQUIRE(raise_overlapping_sections(raised, false, shift, printed_line(8., 0.1, 12., 0.1)));
    const ExtrusionPaths round = top_round_paths(raised, shift, 0.2);
    double length = 0., lowest = 1., highest = 0.;
    for (const ExtrusionPath &path : round) {
        CHECK_FALSE(path.z_contoured);
        for (const Point3 &p : path.polyline.points)
            CHECK(p.z() == 0);
        length += unscale<double>(path.polyline.length());
        lowest  = std::min(lowest, path.mm3_per_mm / 0.02);
        highest = std::max(highest, path.mm3_per_mm / 0.02);
    }
    CHECK_THAT(length, WithinAbs(20., 1e-3));
    // The overlap level gets 50%, the wall level 75%, the ramps what lies between.
    CHECK_THAT(lowest, WithinAbs(0.5, 1e-6));
    CHECK_THAT(highest, WithinAbs(0.75, 1e-6));
    // Wall level, five ramp pieces, overlap level, five ramp pieces, wall level.
    CHECK(round.size() == 13);
}

TEST_CASE("A wall rises once it overlaps the wall before it by the threshold", "[HeightShift]")
{
    // Lines 0.4 mm wide whose centre lines are 0.3 mm apart overlap by 100% - 0.3 / 0.4 = 25% of their width.
    const auto [threshold, rises] = GENERATE(table<double, bool>({
        { 0.1, true }, { 0.25, true }, { 0.3, false }, { 0.5, false } }));
    CAPTURE(threshold);
    HeightShift    with_threshold = shift;
    with_threshold.threshold      = threshold;
    ExtrusionPaths paths          = wall({ { 0., 0. }, { 20., 0. } });
    CHECK(raise_overlapping_sections(paths, false, with_threshold, printed_line(5., 0.3, 15., 0.3)) == rises);
}
