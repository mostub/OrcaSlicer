#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <catch2/matchers/catch_matchers.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <cstddef>
#include <initializer_list>
#include <vector>

#include "libslic3r/ExtrusionEntity.hpp"
#include "libslic3r/GCode/NozzleTrack.hpp"
#include "libslic3r/Point.hpp"
#include "libslic3r/Polyline.hpp"
#include "libslic3r/libslic3r.h"

using namespace Slic3r;

// A path of 0.4 mm width through points in mm. With heights it carries its own Z.
static ExtrusionPath path_through(std::initializer_list<Vec3d> points, bool heights = false)
{
    ExtrusionPath path(erPerimeter, 0.1, 0.4f, 0.2f);
    for (const Vec3d &point : points)
        path.polyline.points.emplace_back(Point3::new_scale(point));
    path.z_contoured = heights;
    return path;
}

static void check_points(const NozzleTrack &track, const std::vector<Vec3d> &expected)
{
    REQUIRE(track.points().size() == expected.size());
    for (size_t i = 0; i < expected.size(); ++i) {
        CAPTURE(i);
        CHECK((unscaled(track.points()[i]) - expected[i]).norm() < 1e-4);
    }
}

TEST_CASE("A track leads back over a printed line and on over the start of a closed wall", "[NozzleTrack]")
{
    const ExtrusionPaths line { path_through({ { 0, 0, 0 }, { 10, 0, 0 } }), path_through({ { 10, 0, 0 }, { 10, 5, 0 } }) };
    check_points(NozzleTrack::from_line_end(line, false), { { 10, 5, 0 }, { 10, 0, 0 }, { 0, 0, 0 } });
    // The wall ends 0.1 mm in front of its start.
    const ExtrusionPaths wall { path_through({ { 0, 0, 0 }, { 10, 0, 0 }, { 10, 10, 0 }, { 0, 10, 0 }, { 0, 0.1, 0 } }) };
    check_points(NozzleTrack::from_line_end(wall, true), { { 0, 0.1, 0 }, { 0, 0, 0 }, { 10, 0, 0 }, { 10, 10, 0 }, { 0, 10, 0 }, { 0, 0.1, 0 } });
}

TEST_CASE("The track in front of a line lies on the line and on the end of a closed wall", "[NozzleTrack]")
{
    const ExtrusionPaths line { path_through({ { 0, 0, 0 }, { 10, 0, 0 } }) };
    check_points(NozzleTrack::from_line_start(line, false), { { 0, 0, 0 }, { 10, 0, 0 } });
    const ExtrusionPaths wall { path_through({ { 0, 0, 0 }, { 10, 0, 0 }, { 10, 10, 0 }, { 0, 0, 0 } }) };
    check_points(NozzleTrack::from_line_start(wall, true), { { 0, 0, 0 }, { 10, 10, 0 }, { 10, 0, 0 }, { 0, 0, 0 } });
}

TEST_CASE("A track ends where the printed line does", "[NozzleTrack]")
{
    ExtrusionPaths line { path_through({ { 0, 0, 0 }, { 10, 0, 0 } }), path_through({ { 10, 0, 0 }, { 20, 0, 0 } }) };
    SECTION("at a gap") { line.front() = path_through({ { 0, 0, 0 }, { 9, 0, 0 } }); }
    SECTION("at a path that does not extrude") { line.front().mm3_per_mm = 0.; }
    check_points(NozzleTrack::from_line_end(line, false), { { 20, 0, 0 }, { 10, 0, 0 } });
}

TEST_CASE("A track is cut along its corners", "[NozzleTrack]")
{
    const ExtrusionPaths line { path_through({ { 0, 0, 0 }, { 3, 0, 0 }, { 3, 5, 0 } }) };
    NozzleTrack          track = NozzleTrack::from_line_end(line, false);
    CHECK_THAT(track.length(), Catch::Matchers::WithinAbs(8., 1e-4));
    SECTION("at its end") {
        track.clip(6.);
        check_points(track, { { 3, 5, 0 }, { 3, 0, 0 }, { 2, 0, 0 } });
    }
    SECTION("at its start") {
        track.advance(6.);
        check_points(track, { { 2, 0, 0 }, { 0, 0, 0 } });
        track.advance(3.);
        CHECK(track.empty());
    }
    SECTION("nowhere, when it is shorter") {
        track.clip(9.);
        CHECK_THAT(track.length(), Catch::Matchers::WithinAbs(8., 1e-4));
    }
}

TEST_CASE("A track longer than its line stays on the line", "[NozzleTrack]")
{
    SECTION("back and forth on an open line") {
        NozzleTrack track = NozzleTrack::from_line_end({ path_through({ { 0, 0, 0 }, { 2, 0, 0 }, { 2, 1, 0 } }) }, false);
        track.extend(7.);
        check_points(track, { { 2, 1, 0 }, { 2, 0, 0 }, { 0, 0, 0 }, { 2, 0, 0 }, { 2, 1, 0 }, { 2, 0, 0 }, { 0, 0, 0 } });
        track.clip(7.);
        check_points(track, { { 2, 1, 0 }, { 2, 0, 0 }, { 0, 0, 0 }, { 2, 0, 0 }, { 2, 1, 0 } , { 2, 0, 0 } });
    }
    SECTION("around a closed wall") {
        NozzleTrack track = NozzleTrack::from_line_end({ path_through({ { 0, 0, 0 }, { 1, 0, 0 }, { 0, 1, 0 }, { 0, 0, 0 } }) }, true);
        track.extend(4.);
        check_points(track, { { 0, 0, 0 }, { 1, 0, 0 }, { 0, 1, 0 }, { 0, 0, 0 }, { 1, 0, 0 }, { 0, 1, 0 }, { 0, 0, 0 } });
    }
    SECTION("but not on one that is hardly there") {
        NozzleTrack track = NozzleTrack::from_line_end({ path_through({ { 0, 0, 0 }, { 0.05, 0, 0 } }) }, false);
        track.extend(4.);
        check_points(track, { { 0.05, 0, 0 }, { 0, 0, 0 } });
    }
}

TEST_CASE("A track goes on over the piece of the line printed before", "[NozzleTrack]")
{
    NozzleTrack       last     = NozzleTrack::from_line_end({ path_through({ { 5, 0, 0 }, { 6, 0, 0 } }) }, false);
    const NozzleTrack previous = NozzleTrack::from_line_end({ path_through({ { 0, 0, 0 }, { 5, 0, 0 } }) }, false);
    const NozzleTrack elsewhere = NozzleTrack::from_line_end({ path_through({ { 0, 3, 0 }, { 5, 3, 0 } }) }, false);
    last.continue_with(elsewhere);
    check_points(last, { { 6, 0, 0 }, { 5, 0, 0 } });
    last.continue_with(previous);
    check_points(last, { { 6, 0, 0 }, { 5, 0, 0 }, { 0, 0, 0 } });
}

TEST_CASE("A track crosses a small gap to the line printed before", "[NozzleTrack]")
{
    const double      max_gap  = GENERATE(0.1, 0.3);
    NozzleTrack       last     = NozzleTrack::from_line_end({ path_through({ { 5.2, 0, 0 }, { 6, 0, 0 } }) }, false);
    const NozzleTrack previous = NozzleTrack::from_line_end({ path_through({ { 0, 0, 0 }, { 5, 0, 0 } }) }, false);
    last.continue_with(previous, max_gap);
    if (max_gap < 0.2)
        check_points(last, { { 6, 0, 0 }, { 5.2, 0, 0 } });
    else
        check_points(last, { { 6, 0, 0 }, { 5.2, 0, 0 }, { 5, 0, 0 }, { 0, 0, 0 } });
}

TEST_CASE("A track ends where the line rises above the nozzle", "[NozzleTrack]")
{
    // Seen from its end the line is level for 2 mm and then rises 0.2 mm over 1 mm.
    const ExtrusionPaths line { path_through({ { 0, 0, 0.2 }, { 7, 0, 0.2 }, { 8, 0, 0 }, { 10, 0, 0 } }, true) };
    NozzleTrack          track = NozzleTrack::from_line_end(line, false);
    SECTION("that stays level") {
        track.clip_below_line(100., 0.);
        CHECK_THAT(track.length(), Catch::Matchers::WithinAbs(2., 0.05));
    }
    SECTION("that rises too slowly") {
        // 0.05 mm per mm meets 0.2 mm per mm after 2 mm of 0.05 at 2.67 mm, a tolerance of 5 um later.
        track.clip_below_line(0., 0.05);
        CHECK_THAT(track.length(), Catch::Matchers::WithinAbs(2.67, 0.05));
    }
    SECTION("unless that rises as fast") {
        track.clip_below_line(0., 0.2);
        CHECK_THAT(track.length(), Catch::Matchers::WithinAbs(10., 1e-3));
    }
}
