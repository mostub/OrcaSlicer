#include <catch2/catch_message.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <catch2/generators/catch_generators_range.hpp>
#include <catch2/matchers/catch_matchers.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <initializer_list>
#include <limits>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "libslic3r/BeckhoffCode.hpp"
#include "libslic3r/Config.hpp"
#include "libslic3r/GCodeReader.hpp"
#include "libslic3r/Geometry.hpp"
#include "libslic3r/Line.hpp"
#include "libslic3r/Point.hpp"
#include "libslic3r/PrintConfig.hpp"
#include "libslic3r/TriangleMesh.hpp"

#include "test_helpers.hpp"

using namespace Slic3r;
using Catch::Matchers::WithinAbs;

namespace {

constexpr double hop          = 0.4; // mm
constexpr double layer_height = 0.2; // mm
constexpr double on_line      = 0.01; // mm, the rounding of the coordinates

std::string slice_lifts(std::initializer_list<ConfigBase::SetDeserializeItem> items, const TriangleMesh &mesh = make_cube(20, 20, 2))
{
    DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
    config.set_deserialize_strict({ { "gcode_flavor", "marlin2" }, { "use_relative_e_distances", 1 }, { "layer_height", layer_height },
                                    { "initial_layer_print_height", layer_height }, { "wall_loops", 2 }, { "top_shell_layers", 0 },
                                    { "bottom_shell_layers", 0 }, { "sparse_infill_density", "0%" }, { "skirt_loops", 0 }, { "seam_position", "back" },
                                    { "seam_slope_type", "none" }, { "retraction_length", 0.8 }, { "retraction_minimum_travel", 0 },
                                    { "retract_when_changing_layer", 1 }, { "wipe", 1 }, { "wipe_distance", 1 }, { "z_hop", hop },
                                    { "z_hop_types", "Slope Lift" }, { "travel_slope", 10 }, { "travel_speed", 150 }, { "outer_wall_speed", 30 },
                                    { "initial_layer_speed", 30 }, { "machine_max_speed_z", "10,10" }, { "travel_speed_z", 0 },
                                    { "reduce_crossing_wall", 0 }, { "machine_start_gcode", "" }, { "machine_end_gcode", "" } });
    config.set_deserialize_strict(items);
    const std::string gcode = Test::slice({ mesh }, config);
    // The header names the time and the options at the end every value.
    const size_t begin = gcode.find("HEADER_BLOCK_END");
    return gcode.substr(begin == std::string::npos ? 0 : begin, gcode.find("; CONFIG_BLOCK_START") - (begin == std::string::npos ? 0 : begin));
}

struct NozzleMove
{
    Vec3d  from, to;
    double f;       // mm/s
    bool   extrudes;
    double xy() const { return (to_2d(to) - to_2d(from)).norm(); }
    double z() const { return to.z() - from.z(); }
    double angle() const { return Geometry::rad2deg(std::atan2(std::abs(this->z()), this->xy())); }
};

std::vector<NozzleMove> steps_of(const std::string &gcode)
{
    std::vector<NozzleMove> steps;
    GCodeReader       reader;
    reader.parse_buffer(gcode, [&](GCodeReader &self, const GCodeReader::GCodeLine &line) {
        if (line.cmd_is("G1") && (line.has_x() || line.has_y() || line.has_z()))
            steps.push_back({ Vec3d(self.x(), self.y(), self.z()), Vec3d(line.new_X(self), line.new_Y(self), line.new_Z(self)), line.new_F(self) / 60.,
                              line.extruding(self) && line.dist_XY(self) > 0. });
    });
    return steps;
}

// Consecutive moves that rise or, with `sign` -1, sink along a slope.
std::vector<std::vector<NozzleMove>> slopes_of(const std::vector<NozzleMove> &steps, int sign)
{
    std::vector<std::vector<NozzleMove>> slopes;
    bool                           on_slope = false;
    // The first moves reach the print.
    const size_t first = std::find_if(steps.begin(), steps.end(), [](const NozzleMove &step) { return step.extrudes; }) - steps.begin();
    for (size_t i = first; i < steps.size(); ++i) {
        const bool slope = !steps[i].extrudes && steps[i].xy() > 1e-3 && sign * steps[i].z() > 1e-4;
        if (slope && !on_slope)
            slopes.emplace_back();
        if (slope)
            slopes.back().push_back(steps[i]);
        on_slope = slope;
    }
    return slopes;
}

double height_of(const std::vector<NozzleMove> &slope) { return std::abs(slope.back().to.z() - slope.front().from.z()); }
double length_of(const std::vector<NozzleMove> &slope)
{
    double length = 0.;
    for (const NozzleMove &step : slope)
        length += step.xy();
    return length;
}

// Distance from a point to the lines printed at a height.
double distance_to_lines(const std::vector<NozzleMove> &steps, const Vec3d &point, double z)
{
    double nearest = std::numeric_limits<double>::max();
    for (const NozzleMove &step : steps)
        if (step.extrudes && std::abs(step.to.z() - z) < 1e-3)
            nearest = std::min(nearest, line_alg::distance_to(Linef(to_2d(step.from), to_2d(step.to)), Vec2d(to_2d(point))));
    return nearest;
}

} // namespace

TEST_CASE("A slope lift along the printed line keeps its angle and stays on the line", "[LiftAlongLine]")
{
    const int    wipe  = GENERATE(0, 1);
    const double angle = GENERATE(3., 10., 45.);
    // A lift at 3 degrees goes round the corners of the small part.
    const double size  = GENERATE(20., 4.);
    CAPTURE(wipe, angle, size);
    const std::vector<NozzleMove> steps  = steps_of(slice_lifts({ { "z_hop_follow_path", 1 }, { "wipe", wipe }, { "travel_slope", angle } }, make_cube(size, size, 2)));
    const auto              slopes = slopes_of(steps, 1);
    REQUIRE(slopes.size() > 10);
    size_t corners = 0;
    for (const std::vector<NozzleMove> &slope : slopes) {
        CAPTURE(slope.front().from, slope.back().to);
        CHECK_THAT(height_of(slope), WithinAbs(hop, 0.002));
        CHECK_THAT(length_of(slope), WithinAbs(hop / std::tan(Geometry::deg2rad(angle)), 0.02));
        CHECK_THAT(Geometry::rad2deg(std::atan2(height_of(slope), length_of(slope))), WithinAbs(angle, 0.2));
        for (const NozzleMove &step : slope)
            CHECK(distance_to_lines(steps, step.to, slope.front().from.z()) < on_line);
        for (size_t i = 1; i < slope.size(); ++i) {
            const Vec2d a = to_2d(slope[i - 1].to) - to_2d(slope[i - 1].from), b = to_2d(slope[i].to) - to_2d(slope[i].from);
            corners += a.normalized().dot(b.normalized()) < 0.5;
        }
    }
    if (size < 10. && angle < 5.)
        CHECK(corners > 0);
}

TEST_CASE("The layer distance follows a lift along the printed line vertically", "[LiftAlongLine]")
{
    const std::vector<NozzleMove> steps = steps_of(slice_lifts({ { "z_hop_follow_path", 1 } }));
    size_t                  layer_changes = 0;
    for (size_t i = 1; i < steps.size(); ++i)
        if (steps[i].xy() < 1e-3 && steps[i].z() > 1e-3 && steps[i - 1].z() > 1e-4 && steps[i - 1].xy() > 1e-3) {
            CHECK_THAT(steps[i].z(), WithinAbs(layer_height, 1e-3));
            ++layer_changes;
        }
    // 10 layers
    CHECK(layer_changes == 9);
}

TEST_CASE("Lifting along the printed line changes only slope lifts", "[LiftAlongLine]")
{
    const std::string type = GENERATE("Normal Lift", "Spiral Lift", "Auto Lift", "Slope Lift");
    const int         wipe = GENERATE(0, 1);
    CAPTURE(type, wipe);
    const std::string off = slice_lifts({ { "z_hop_types", type }, { "wipe", wipe }, { "z_hop_follow_path", 0 } });
    const std::string on  = slice_lifts({ { "z_hop_types", type }, { "wipe", wipe }, { "z_hop_follow_path", 1 } });
    CHECK((off == on) == (type != "Slope Lift"));
}

TEST_CASE("Moving along the printed line leaves a spiral vase as it is", "[LiftAlongLine]")
{
    const std::string option = GENERATE("z_hop_follow_path", "z_lower_follow_path");
    CAPTURE(option);
    const std::string off = slice_lifts({ { "spiral_mode", 1 }, { "wall_loops", 1 }, { option, 0 } });
    CHECK(off == slice_lifts({ { "spiral_mode", 1 }, { "wall_loops", 1 }, { option, 1 } }));
}

TEST_CASE("Moving along the printed line leaves the tool change and the way to the prime tower as they are", "[LiftAlongLine]")
{
    const auto slice_two_filaments = [](int follow) {
        DynamicPrintConfig config = Test::multifilament_config(2, { { "enable_prime_tower", 1 }, { "wipe_tower_x", "20" }, { "wipe_tower_y", "20" }, { "outer_wall_filament_id", 1 },
                                                                    { "inner_wall_filament_id", 2 }, { "wall_loops", 2 }, { "skirt_loops", 0 }, { "z_hop", "0.4" }, { "z_hop_types", "Slope Lift" },
                                                                    { "travel_slope", "10" }, { "z_hop_follow_path", follow }, { "z_lower_follow_path", follow } });
        return Test::slice({ make_cube(20, 20, 2) }, config);
    };
    // From the last line before each tool change to its end.
    const auto tool_changes = [](const std::string &text) {
        std::istringstream       gcode(text);
        std::vector<std::string> changes;
        std::string              block;
        bool                     in_change = false;
        for (std::string line; std::getline(gcode, line);) {
            if (line.rfind("M73", 0) == 0)
                continue; // progress
            if (!in_change && line.rfind("G1 X", 0) == 0 && line.find(" E") != std::string::npos)
                block.clear();
            block += line + "\n";
            if (line.find("CP TOOLCHANGE START") != std::string::npos)
                in_change = true;
            else if (line.find("CP TOOLCHANGE END") != std::string::npos) {
                changes.push_back(block);
                in_change = false;
            }
        }
        return changes;
    };
    const std::string              gcode_off = slice_two_filaments(0), gcode_on = slice_two_filaments(1);
    const std::vector<std::string> off = tool_changes(gcode_off), on = tool_changes(gcode_on);
    // Behind the tool change the nozzle follows the lines.
    CHECK(gcode_on.find("lower along the line") != std::string::npos);
    CHECK(gcode_off.find("lower along the line") == std::string::npos);
    REQUIRE(off.size() > 5);
    REQUIRE(on.size() == off.size());
    for (size_t i = 0; i < off.size(); ++i)
        CHECK(on[i] == off[i]);
}

TEST_CASE("A lift along the printed line starts where the moving retraction ends", "[LiftAlongLine][Beckhoff]")
{
    const double offset = GENERATE(-0.5, 0., 0.5);
    CAPTURE(offset);
    const std::string gcode = slice_lifts({ { "gcode_flavor", "beckhoffcode" }, { "z_hop_follow_path", 1 }, { "beckhoff_retract_time", 60 },
                                            { "beckhoff_wipe_length", 0.5 }, { "beckhoff_retract_offset", offset }, { "beckhoff_unretract_time", 60 },
                                            { "beckhoff_unretract_length", 4 }, { "beckhoff_unretract_offset", -1 } });
    const std::vector<NozzleMove> steps = steps_of(gcode);
    std::vector<Vec3d>      ends;
    GCodeReader             reader;
    reader.parse_buffer(gcode, [&ends](GCodeReader &self, const GCodeReader::GCodeLine &line) {
        if (line.raw().find("BECKHOFF_RETRACT_END") != std::string::npos)
            ends.emplace_back(self.x(), self.y(), self.z());
    });
    const auto slopes = slopes_of(steps, 1);
    REQUIRE(slopes.size() > 10);
    REQUIRE(ends.size() >= slopes.size());
    for (size_t i = 0; i < slopes.size(); ++i) {
        const Vec3d start = slopes[i].front().from;
        CAPTURE(i, start);
        const bool starts_at_end = std::any_of(ends.begin(), ends.end(), [&start](const Vec3d &end) { return (end - start).norm() < 0.005; });
        CHECK(starts_at_end);
        CHECK_THAT(length_of(slopes[i]), WithinAbs(hop / std::tan(Geometry::deg2rad(10.)), 0.02));
        for (const NozzleMove &step : slopes[i])
            CHECK(distance_to_lines(steps, step.to, slopes[i].front().from.z()) < on_line);
    }

    // The exported file keeps its format.
    std::istringstream in(gcode);
    std::ostringstream out;
    beckhoff_code_convert(in, out);
    std::istringstream exported(out.str());
    size_t             lines = 0;
    for (std::string line; std::getline(exported, line); ++lines) {
        const std::string command = line.substr(0, line.find(' '));
        CAPTURE(line);
        const bool known = command == "G90" || command == "M82" || command == "G1" || command == "G2" || command == "G3" || command == "M30";
        CHECK(known);
    }
    CHECK(lines > 100);
}

TEST_CASE("A lift along the printed line keeps to the Z speed of the machine and the speed of the outer wall", "[LiftAlongLine]")
{
    // Z speed 10 mm/s and outer wall 30 mm/s: the wall limits the flat angles, Z the steep one.
    const double angle = GENERATE(3., 10., 45.);
    CAPTURE(angle);
    const double            rad      = Geometry::deg2rad(angle);
    const double            expected = std::min(10. / std::sin(rad), 30. / std::cos(rad));
    const std::vector<NozzleMove> steps    = steps_of(slice_lifts({ { "z_hop_follow_path", 1 }, { "travel_slope", angle } }));
    const auto              slopes   = slopes_of(steps, 1);
    REQUIRE(slopes.size() > 10);
    for (const std::vector<NozzleMove> &slope : slopes)
        for (const NozzleMove &step : slope)
            CHECK_THAT(step.f, WithinAbs(expected, 0.02));
    // The distance between the layers behind the lift.
    size_t layer_changes = 0;
    for (size_t i = 1; i < steps.size(); ++i)
        if (steps[i].xy() < 1e-3 && steps[i].z() > 1e-3 && steps[i - 1].z() > 1e-4 && steps[i - 1].xy() > 1e-3) {
            CHECK_THAT(steps[i].f, WithinAbs(10., 0.02));
            ++layer_changes;
        }
    CHECK(layer_changes == 9);
}

TEST_CASE("The Z speed of a lift along the printed line is that of travel_speed_z where that is lower", "[LiftAlongLine]")
{
    const double travel_speed_z = GENERATE(0., 5., 20.);
    CAPTURE(travel_speed_z);
    const double expected = (travel_speed_z == 5. ? 5. : 10.) / std::sin(Geometry::deg2rad(45.));
    const auto   slopes   = slopes_of(steps_of(slice_lifts({ { "z_hop_follow_path", 1 }, { "travel_slope", 45 }, { "travel_speed_z", travel_speed_z } })), 1);
    REQUIRE(slopes.size() > 10);
    for (const std::vector<NozzleMove> &slope : slopes)
        for (const NozzleMove &step : slope)
            CHECK_THAT(step.f, WithinAbs(expected, 0.02));
}

TEST_CASE("A descent along the printed line reaches its start at the angle of the slope", "[LiftAlongLine]")
{
    const double angle = GENERATE(3., 10., 45.);
    const int    lift  = GENERATE(0, 1);
    CAPTURE(angle, lift);
    const double            rad      = Geometry::deg2rad(angle);
    const double            expected = std::min(10. / std::sin(rad), 30. / std::cos(rad));
    const std::vector<NozzleMove> steps    = steps_of(slice_lifts({ { "z_lower_follow_path", 1 }, { "z_hop_follow_path", lift }, { "travel_slope", angle } }));
    const auto              slopes   = slopes_of(steps, -1);
    REQUIRE(slopes.size() > 10);
    for (const std::vector<NozzleMove> &slope : slopes) {
        const Vec3d end = slope.back().to;
        CAPTURE(slope.front().from, end);
        CHECK_THAT(height_of(slope), WithinAbs(hop, 0.002));
        CHECK_THAT(length_of(slope), WithinAbs(hop / std::tan(rad), 0.02));
        for (const NozzleMove &step : slope) {
            CHECK(distance_to_lines(steps, step.from, end.z()) < on_line);
            CHECK_THAT(step.f, WithinAbs(expected, 0.02));
        }
        const bool starts_line = std::any_of(steps.begin(), steps.end(), [&end](const NozzleMove &step) { return step.extrudes && (step.from - end).norm() < 0.002; });
        CHECK(starts_line);
    }
}

TEST_CASE("A descent along a gap fill uses all pieces of the line", "[LiftAlongLine]")
{
    // A wedge: the gap between its walls gets wider, and the gap fill a path for each width.
    indexed_triangle_set wedge = make_cube(20, 2.6, 2).its;
    for (Vec3f &vertex : wedge.vertices)
        if (vertex.x() < 10.f)
            vertex.y() *= 0.8f;
    const double                  angle  = 5.;
    const std::vector<NozzleMove> steps  = steps_of(slice_lifts({ { "z_lower_follow_path", 1 }, { "travel_slope", angle }, { "wall_generator", "classic" },
                                                                  { "gap_fill_target", "everywhere" }, { "filter_out_gap_fill", 0 }, { "sparse_infill_density", "10%" } }, TriangleMesh(wedge)));
    const double                  length = hop / std::tan(Geometry::deg2rad(angle));
    size_t                        lines  = 0;
    for (const std::vector<NozzleMove> &slope : slopes_of(steps, -1)) {
        const Vec3d end = slope.back().to;
        // The line behind the descent, to its next travel.
        size_t first = 0;
        while (first < steps.size() && !(steps[first].extrudes && (steps[first].from - end).norm() < 0.002))
            ++first;
        double line_length = 0.;
        for (size_t i = first; i < steps.size() && steps[i].extrudes; ++i)
            line_length += steps[i].xy();
        if (first == steps.size() || steps[first].xy() > 0.8 * length || line_length < length + 0.1)
            continue;
        ++lines;
        CAPTURE(end, line_length);
        CHECK_THAT(length_of(slope), WithinAbs(length, 0.02));
        for (const NozzleMove &step : slope)
            CHECK(distance_to_lines(steps, step.from, end.z()) < on_line);
    }
    CHECK(lines > 5);
}

TEST_CASE("Retraction, lift, descent and unretraction keep their lengths on lines shorter than they are", "[LiftAlongLine][Beckhoff]")
{
    // Two parts of one short line each: a small wall, or a line with two ends.
    const bool   closed = GENERATE(true, false);
    const double offset = GENERATE(-0.5, 0., 0.5);
    CAPTURE(closed, offset);
    TriangleMesh parts = make_cube(1.4, closed ? 1.4 : 0.5, 2);
    TriangleMesh other = parts;
    other.translate(10.f, 0.f, 0.f);
    parts.merge(other);
    const std::string gcode = slice_lifts({ { "gcode_flavor", "beckhoffcode" }, { "wall_generator", "arachne" }, { "wall_loops", 1 }, { "z_hop_follow_path", 1 },
                                            { "z_lower_follow_path", 1 }, { "beckhoff_retract_time", 12 }, { "beckhoff_wipe_length", 5 },
                                            { "beckhoff_retract_offset", offset }, { "beckhoff_unretract_time", 120 }, { "beckhoff_unretract_length", 5 },
                                            { "beckhoff_unretract_offset", offset } }, parts);
    const std::vector<NozzleMove> steps = steps_of(gcode);
    // The first travel of the print comes from no line, and the way to its first line is not the track of that line.
    for (const int sign : { 1, -1 }) {
        const auto slopes = slopes_of(steps, sign);
        REQUIRE(slopes.size() > 10);
        for (size_t i = 1; i < slopes.size(); ++i) {
            const std::vector<NozzleMove> &slope = slopes[i];
            const double line_z = sign > 0 ? slope.front().from.z() : slope.back().to.z();
            CAPTURE(sign, slope.front().from, slope.back().to);
            CHECK_THAT(height_of(slope), WithinAbs(hop, 0.002));
            CHECK_THAT(length_of(slope), WithinAbs(hop / std::tan(Geometry::deg2rad(10.)), 0.02));
            for (const NozzleMove &step : slope) {
                CHECK(distance_to_lines(steps, step.from, line_z) < on_line);
                CHECK(distance_to_lines(steps, step.to, line_z) < on_line);
            }
        }
    }
    std::vector<double> lengths[2]; // mm of the retractions and of the unretractions
    int                 window = -1;
    GCodeReader         reader;
    reader.parse_buffer(gcode, [&](GCodeReader &self, const GCodeReader::GCodeLine &line) {
        const std::string &raw    = line.raw();
        const auto         begins = [&](int which) {
            if (window != which)
                lengths[which].push_back(0.);
            window = which;
        };
        if (raw.find("BECKHOFF_RETRACT_START") != std::string::npos)
            begins(0);
        else if (raw.find("BECKHOFF_UNRETRACT:") != std::string::npos)
            begins(1);
        else if (raw.find("RETRACT_END") != std::string::npos)
            window = -1;
        else if (window >= 0 && line.dist_XY(self) > 0.) {
            lengths[window].back() += line.dist_XY(self);
            CHECK(line.dist_Z(self) == 0.);
        }
    });
    for (const std::vector<double> &windows : lengths) {
        REQUIRE(windows.size() > 10);
        for (size_t i = 1; i < windows.size(); ++i)
            CHECK_THAT(windows[i], WithinAbs(5., 0.02));
    }
}

TEST_CASE("Without the option the nozzle comes down vertically", "[LiftAlongLine]")
{
    const int lift = GENERATE(0, 1);
    CAPTURE(lift);
    CHECK(slopes_of(steps_of(slice_lifts({ { "z_lower_follow_path", 0 }, { "z_hop_follow_path", lift } })), -1).empty());
}

TEST_CASE("Lowering along the printed line changes only slope lifts", "[LiftAlongLine]")
{
    const std::string type = GENERATE("Normal Lift", "Spiral Lift", "Auto Lift", "Slope Lift");
    CAPTURE(type);
    const std::string off = slice_lifts({ { "z_hop_types", type }, { "z_lower_follow_path", 0 } });
    const std::string on  = slice_lifts({ { "z_hop_types", type }, { "z_lower_follow_path", 1 } });
    CHECK((off == on) == (type != "Slope Lift"));
}

TEST_CASE("A moving unretraction starts at the height of the line behind a descent along it", "[LiftAlongLine][Beckhoff]")
{
    const double      offset = GENERATE(-1., 0., 1.);
    CAPTURE(offset);
    const std::string gcode  = slice_lifts({ { "gcode_flavor", "beckhoffcode" }, { "z_hop_follow_path", 1 }, { "z_lower_follow_path", 1 },
                                             { "beckhoff_retract_time", 60 }, { "beckhoff_wipe_length", 0.5 }, { "beckhoff_retract_offset", 0 },
                                             { "beckhoff_unretract_time", 60 }, { "beckhoff_unretract_length", 4 }, { "beckhoff_unretract_offset", offset } });
    const auto  slopes = slopes_of(steps_of(gcode), -1);
    REQUIRE(slopes.size() > 10);
    std::vector<double> distances; // mm the nozzle moves from the end of the descent to the unretraction, around corners too
    double              moved = 0.;
    bool                in_window = false;
    GCodeReader         reader;
    reader.parse_buffer(gcode, [&](GCodeReader &self, const GCodeReader::GCodeLine &line) {
        if (line.raw().find("BECKHOFF_UNRETRACT:") != std::string::npos) {
            if (!in_window)
                distances.push_back(moved);
            in_window = true;
        } else if (line.raw().find("BECKHOFF_UNRETRACT_END") != std::string::npos)
            in_window = false;
        if (line.dist_XY(self) > 0.)
            moved = line.dist_Z(self) < -1e-4 ? 0. : moved + line.dist_XY(self);
    });
    for (const std::vector<NozzleMove> &slope : slopes) {
        CAPTURE(slope.back().to);
        CHECK_THAT(height_of(slope), WithinAbs(hop, 0.002));
    }
    // The descent ends where the unretraction begins, also where the offset moves the start of the line.
    size_t behind = 0;
    for (const double distance : distances)
        if (std::abs(distance) < 0.005)
            ++behind;
    CAPTURE(distances);
    CHECK(behind == slopes.size());
}

TEST_CASE("The last moving retraction is followed by the lift along the line too", "[LiftAlongLine][Beckhoff]")
{
    const double offset = GENERATE(-2., 0., 2.);
    const int    follow = GENERATE(0, 1);
    CAPTURE(offset, follow);
    const std::string gcode = slice_lifts({ { "gcode_flavor", "beckhoffcode" }, { "z_hop_follow_path", follow }, { "beckhoff_retract_time", 120 },
                                            { "beckhoff_wipe_length", 1 }, { "beckhoff_retract_offset", offset },
                                            { "machine_end_gcode", "; end at {layer_z}\nG1 E-1 F2100\nG1 Z40 F720\nG1 X0 Y105 F3000" } });
    const size_t end = gcode.find("; end at ");
    REQUIRE(end != std::string::npos);
    // The end G-code gets the height of the last layer, not that of the lift.
    CHECK(gcode.compare(end, 13, "; end at 2\nG1", 13) == 0);
    const size_t last = gcode.rfind(";BECKHOFF_RETRACT_START");
    REQUIRE(last < end);
    double      retracted = 0., risen = 0., way = 0.;
    GCodeReader reader;
    bool        reached = false, inside = false;
    size_t      count = 0;
    const size_t windows = [&gcode] {
        size_t n = 0;
        for (size_t at = gcode.find(";BECKHOFF_RETRACT_START"); at != std::string::npos; at = gcode.find(";BECKHOFF_RETRACT_START", at + 1))
            ++n;
        return n;
    }();
    reader.parse_buffer(gcode.substr(0, end), [&](GCodeReader &self, const GCodeReader::GCodeLine &line) {
        if (line.raw().find("BECKHOFF_RETRACT_START") != std::string::npos)
            inside = reached = ++count == windows;
        else if (line.raw().find("BECKHOFF_RETRACT_END") != std::string::npos)
            inside = false;
        else if (reached && line.cmd_is("G1")) {
            (inside ? retracted : way) += line.dist_XY(self);
            risen += line.dist_Z(self);
        }
    });
    CHECK_THAT(retracted, WithinAbs(1., 0.005));
    CHECK_THAT(risen, WithinAbs(follow ? hop : 0., 0.002));
    CHECK_THAT(way, WithinAbs(follow ? hop / std::tan(Geometry::deg2rad(10.)) : 0., 0.02));
}

TEST_CASE("No retraction of the slicer stands still at the end of an object or in front of a tool change", "[LiftAlongLine][Beckhoff]")
{
    const std::string at      = GENERATE("object", "tool");
    const double      offset  = GENERATE(-2., 0., 2.);
    const bool        by_tool = at == "tool";
    CAPTURE(at, offset);
    DynamicPrintConfig config = by_tool ? Test::multifilament_config(2, { { "outer_wall_filament_id", 1 }, { "inner_wall_filament_id", 1 },
                                                                          { "sparse_infill_filament_id", 2 }, { "sparse_infill_density", "20%" } }) :
                                          DynamicPrintConfig::full_print_config();
    config.set_deserialize_strict({ { "gcode_flavor", "beckhoffcode" }, { "use_relative_e_distances", 1 }, { "layer_height", layer_height },
                                    { "initial_layer_print_height", layer_height }, { "top_shell_layers", 0 }, { "bottom_shell_layers", 0 },
                                    { "skirt_loops", 0 }, { "enable_prime_tower", 0 }, { "z_hop_types", "Slope Lift" }, { "z_hop_follow_path", 1 },
                                    { "retract_when_changing_layer", 1 }, { "beckhoff_retract_time", 120 }, { "beckhoff_wipe_length", 1 },
                                    { "beckhoff_retract_offset", offset }, { "machine_start_gcode", "" }, { "machine_end_gcode", "" } });
    if (!by_tool)
        config.set_deserialize_strict({ { "print_sequence", "by object" }, { "sparse_infill_density", "0%" } });
    const std::string gcode = by_tool ? Test::slice({ make_cube(20, 20, 2) }, config) : Test::slice({ make_cube(20, 20, 2), make_cube(20, 20, 2) }, config);

    size_t              standing = 0, tools = 0;
    std::vector<double> lengths;
    bool                inside = false, printed = false;
    GCodeReader         reader;
    reader.parse_buffer(gcode, [&](GCodeReader &self, const GCodeReader::GCodeLine &line) {
        if (line.raw().find("BECKHOFF_RETRACT_START") != std::string::npos) {
            lengths.push_back(0.);
            inside = true;
        } else if (line.raw().find("BECKHOFF_RETRACT_END") != std::string::npos)
            inside = false;
        tools += line.cmd_is("T0") || line.cmd_is("T1");
        if (!line.cmd_is("G1"))
            return;
        printed |= line.extruding(self) && line.dist_XY(self) > 0.;
        if (inside)
            lengths.back() += line.dist_XY(self);
        else if (printed && line.dist_E(self) < -1e-6)
            ++standing;
    });
    CHECK(gcode.find("BECKHOFF_OFFSET") == std::string::npos);
    CHECK(standing == 0);
    CHECK((tools > 10) == by_tool);
    REQUIRE(lengths.size() > 10);
    // The first retraction has no line in front of it.
    for (size_t i = 1; i < lengths.size(); ++i)
        CHECK_THAT(lengths[i], WithinAbs(1., 0.005));
}
