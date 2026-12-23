#include <catch2/catch_all.hpp>

#include "libslic3r/libslic3r.h"
#include "libslic3r/BoundingBox.hpp"
#include "libslic3r/ClipperUtils.hpp"
#include "libslic3r/ExtrusionEntity.hpp"
#include "libslic3r/ExtrusionEntityCollection.hpp"
#include "libslic3r/GapFillByThreshold.hpp"
#include "libslic3r/Layer.hpp"
#include "libslic3r/Model.hpp"
#include "libslic3r/Print.hpp"
#include "libslic3r/PrintConfig.hpp"
#include "libslic3r/TriangleMesh.hpp"

#include "test_helpers.hpp"

#include <algorithm>
#include <cmath>
#include <initializer_list>
#include <string>
#include <vector>

using namespace Slic3r;
using Catch::Matchers::WithinAbs;

namespace {

constexpr double fill_width = 2.5;

GapFillThresholds percent_thresholds(double from, double to)
{
    return { scaled<double>(3.), scaled<double>(fill_width), scaled<double>(0.01 * from * fill_width),
             scaled<double>(0.01 * to * fill_width), 0., 0. };
}

// 3mm wall lines, 2.5mm sparse infill lines, one wall.
DynamicPrintConfig wall_config(double from, double to, const char *overlap, double layer_height)
{
    DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
    config.set_deserialize_strict({
        { "wall_generator", "classic" },
        { "wall_loops", 1 },
        { "nozzle_diameter", "3" },
        { "max_layer_height", "3" },
        { "line_width", 3 },
        { "outer_wall_line_width", 3 },
        { "inner_wall_line_width", 3 },
        { "internal_solid_infill_line_width", 3 },
        { "top_surface_line_width", 3 },
        { "initial_layer_line_width", 0 },
        { "sparse_infill_line_width", fill_width },
        { "sparse_infill_density", "20%" },
        { "top_shell_layers", 0 },
        { "bottom_shell_layers", 0 },
        { "layer_height", layer_height },
        { "initial_layer_print_height", layer_height },
        { "outer_wall_overlap", overlap },
        { "elefant_foot_compensation", 0 },
        { "filter_out_gap_fill", 0 },
        { "brim_type", "no_brim" },
        { "skirt_loops", 0 },
        { "gap_fill_target", "nowhere" },
        { "gap_fill_by_threshold", true },
        { "gap_fill_from", std::to_string(from) + "%" },
        { "gap_fill_to", std::to_string(to) + "%" },
    });
    return config;
}

struct Cut
{
    std::vector<double> gap_lines; // where the gap fill crosses the middle of the strip, from its middle, in mm
    std::vector<double> widths;
    bool                infill = false; // whether the middle of the strip is left to the infill
    double              area   = 0.;    // of all the infill, in mm2
};

void slice(Print &print, Model &model, TriangleMesh mesh, const DynamicPrintConfig &config)
{
    ModelObject *object = model.add_object();
    object->name = "gap.stl";
    object->add_volume(std::move(mesh), ModelVolumeType::MODEL_PART, false);
    object->add_instance();
    object->ensure_on_bed();
    print.auto_assign_extruders(object);
    print.apply(model, config);
    print.validate();
    print.set_status_silent();
    print.process();
}

ExtrusionPaths gap_paths(const Layer &layer)
{
    ExtrusionPaths out;
    for (const LayerRegion *region : layer.regions())
        for (const ExtrusionEntity *entity : region->fills.flatten().entities)
            if (entity->role() == erGapFill) {
                if (const auto *loop = dynamic_cast<const ExtrusionLoop *>(entity))
                    append(out, loop->paths);
                else
                    out.push_back(*static_cast<const ExtrusionPath *>(entity));
            }
    return out;
}

Cut cut_strip(double gap, double from, double to, const char *overlap = "0%", double layer_height = 0.5)
{
    Print print;
    Model model;
    slice(print, model, make_cube(6. + gap, 80., 3. * layer_height), wall_config(from, to, overlap, layer_height));
    const Layer &layer  = *print.objects().front()->layers()[1];
    const Point  middle = get_extents(layer.lslices).center();
    Cut          out;
    for (const ExtrusionPath &path : gap_paths(layer)) {
        const Points points = path.polyline.to_polyline().points;
        for (size_t i = 0; i + 1 < points.size(); ++ i)
            if ((points[i].y() < middle.y()) != (points[i + 1].y() < middle.y())) {
                out.gap_lines.push_back(unscaled<double>(points[i].x() - middle.x()));
                out.widths.push_back(path.width);
            }
    }
    std::sort(out.gap_lines.begin(), out.gap_lines.end());
    for (const LayerRegion *region : layer.regions())
        for (const Surface &surface : region->fill_surfaces.surfaces) {
            out.infill |= surface.expolygon.contains(middle);
            out.area += surface.expolygon.area() * SCALING_FACTOR * SCALING_FACTOR;
        }
    return out;
}

} // namespace

TEST_CASE("The number of gap fill lines follows the gap in shares of the infill width", "[GapFillThresholds]")
{
    auto count = [](double gap, double from, double to) {
        return gap_fill_line_count(scaled<double>(0.01 * gap * fill_width), percent_thresholds(from, to));
    };
    CHECK(count(80., 0., 75.) == -1);
    CHECK(count(80., 0., 80.) == 1);
    CHECK(count(100., 0., 300.) == 1);
    CHECK(count(120., 0., 150.) == 2);
    CHECK(count(200., 0., 300.) == 2);
    CHECK(count(220., 0., 250.) == 3);
    CHECK(count(-20., -20., 100.) == 1);
    CHECK(count(-20., 0., 100.) == 0);
    CHECK(count(-100., -100., 100.) == 1);
    CHECK(count(-102., -100., 100.) == 0);
    // An upper threshold below the lower one leaves no gap for gap fill.
    for (double gap = -100.; gap <= 300.; gap += 5.)
        CHECK(count(gap, 50., 20.) <= 0);
}

TEST_CASE("A gap between two outer walls is filled between the thresholds only", "[GapFillThresholds]")
{
    const double layer_height = GENERATE(0.22, 2.);
    CAPTURE(layer_height);
    SECTION("above the upper threshold the infill takes the gap") {
        const Cut cut = cut_strip(2., 0., 75., "0%", layer_height);
        CHECK(cut.gap_lines.empty());
        CHECK(cut.infill);
    }
    SECTION("one line in the middle, as wide as the infill, and no infill") {
        const Cut cut = cut_strip(2., 0., 80., "0%", layer_height);
        REQUIRE(cut.gap_lines.size() == 1);
        CHECK_THAT(cut.gap_lines[0], WithinAbs(0., 0.02));
        CHECK_THAT(cut.widths[0], WithinAbs(fill_width, 0.001));
        CHECK_THAT(cut.area, WithinAbs(0., 0.001));
    }
    SECTION("two lines beside each other above 100%") {
        const Cut cut = cut_strip(3., 0., 150., "0%", layer_height);
        REQUIRE(cut.gap_lines.size() == 2);
        CHECK_THAT(cut.gap_lines[0], WithinAbs(-0.75, 0.02));
        CHECK_THAT(cut.gap_lines[1], WithinAbs(0.75, 0.02));
        CHECK_THAT(cut.widths[0], WithinAbs(fill_width, 0.001));
        CHECK_THAT(cut.area, WithinAbs(0., 0.001));
    }
    SECTION("three lines beside each other above 200%") {
        const Cut cut = cut_strip(5.5, 0., 250., "0%", layer_height);
        REQUIRE(cut.gap_lines.size() == 3);
        CHECK_THAT(cut.gap_lines[0], WithinAbs(-5.5 / 3., 0.02));
        CHECK_THAT(cut.gap_lines[1], WithinAbs(0., 0.02));
        CHECK_THAT(cut.gap_lines[2], WithinAbs(5.5 / 3., 0.02));
        CHECK_THAT(cut.area, WithinAbs(0., 0.001));
    }
    SECTION("below the lower threshold the gap stays empty") {
        const Cut cut = cut_strip(2., 90., 200., "0%", layer_height);
        CHECK(cut.gap_lines.empty());
        CHECK_THAT(cut.area, WithinAbs(0., 0.001));
    }
}

TEST_CASE("Overlapping walls get gap fill down to a negative lower threshold", "[GapFillThresholds]")
{
    CHECK(cut_strip(-0.5, -20., 100., "90%").gap_lines.size() == 1);
    const Cut above = cut_strip(-0.5, 0., 100., "90%");
    CHECK(above.gap_lines.empty());
    CHECK_THAT(above.area, WithinAbs(0., 0.001));
    // An overlap of a whole infill line is the limit.
    CHECK(cut_strip(-2.5, -100., 100., "90%").gap_lines.size() == 1);
    CHECK(cut_strip(-2.6, -100., 100., "90%").gap_lines.empty());
}

// The first layer has its own line width, the thresholds still go by the sparse infill's.
TEST_CASE("The first layer gets the same gap fill as the others", "[GapFillThresholds]")
{
    const double to = GENERATE(75., 80.);
    CAPTURE(to);
    DynamicPrintConfig config = wall_config(0., to, "0%", 0.5);
    config.set_deserialize_strict({ { "initial_layer_line_width", 3 } });
    Print print;
    Model model;
    slice(print, model, make_cube(8., 80., 1.5), config);
    for (const Layer *layer : print.objects().front()->layers()) {
        const ExtrusionPaths paths = gap_paths(*layer);
        CHECK(paths.size() == (to < 80. ? 0 : 1));
        for (const ExtrusionPath &path : paths)
            CHECK_THAT(path.width, WithinAbs(fill_width, 0.001));
    }
}

TEST_CASE("The lower gap fill threshold stops at -100%", "[GapFillThresholds]")
{
    CHECK(print_config_def.get("gap_fill_from")->min == -100);
    const DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
    CHECK_FALSE(config.opt_bool("gap_fill_by_threshold"));
}

TEST_CASE("Corners of a wide area get infill, not gap fill", "[GapFillThresholds]")
{
    Print print;
    Model model;
    slice(print, model, make_cube(60., 60., 1.5), wall_config(-100., 100., "0%", 0.5));
    for (const Layer *layer : print.objects().front()->layers()) {
        CHECK(gap_paths(*layer).empty());
        CHECK_FALSE(layer->regions().front()->fill_surfaces.empty());
    }
}

// The ring's gap has one width all around: closed lines, whatever the outline's facets.
TEST_CASE("The gap of a tube gets lines all around", "[GapFillThresholds]")
{
    const double gap   = GENERATE(2., 3., 5.5);
    const size_t lines = size_t(std::ceil(gap / fill_width));
    CAPTURE(gap);
    ExPolygon ring;
    for (int i = 0; i < 128; ++ i)
        ring.contour.points.emplace_back(Point::new_scale(40. * std::cos(i * PI / 64.), 40. * std::sin(i * PI / 64.)));
    Polygon hole;
    for (int i = 127; i >= 0; -- i)
        hole.points.emplace_back(Point::new_scale((37. - gap) * std::cos(i * PI / 64.), (37. - gap) * std::sin(i * PI / 64.)));
    ring.holes.emplace_back(hole);
    GapFillByThreshold out;
    gap_fill_by_threshold({ ring }, {}, percent_thresholds(0., 300.), out);
    REQUIRE(out.lines.size() == lines);
    std::vector<double> radii;
    for (const Polyline &line : out.lines) {
        CHECK(line.first_point() == line.last_point());
        radii.push_back(unscaled<double>(line.length()) / (2. * PI));
    }
    std::sort(radii.begin(), radii.end());
    for (size_t i = 0; i < lines; ++ i)
        CHECK_THAT(radii[i], WithinAbs(38.5 - 0.5 * gap + (i - 0.5 * (lines - 1)) * gap / lines, 0.05));
    // Nothing the infill could use is left beside the lines.
    CHECK(opening_ex(diff_ex({ ring }, union_(out.covered)), scaled<float>(0.05)).empty());
}

// A wedge that opens from an overlap of 2mm to a gap of 7mm: empty, one line, two lines, infill, each once.
TEST_CASE("A widening gap changes the number of lines where it passes a threshold", "[GapFillThresholds]")
{
    ExPolygon wedge;
    wedge.contour.points = { Point::new_scale(0., -0.5), Point::new_scale(100., -5.), Point::new_scale(100., 5.), Point::new_scale(0., 0.5) };
    GapFillByThreshold out;
    gap_fill_by_threshold({ wedge }, {}, percent_thresholds(20., 200.), out);
    REQUIRE(out.lines.size() == 3);
    std::vector<BoundingBox> boxes;
    for (const Polyline &line : out.lines)
        boxes.emplace_back(get_extents(line));
    std::sort(boxes.begin(), boxes.end(), [](const BoundingBox &a, const BoundingBox &b) { return a.min.x() < b.min.x(); });
    // Centre lines 1mm + 0.09mm per mm apart, 3mm of it walls: 0.5mm at 27.8mm, 2.5mm at 50mm, 5mm at 77.8mm.
    CHECK_THAT(unscaled<double>(boxes[0].min.x()), WithinAbs(27.8, 0.3));
    CHECK_THAT(unscaled<double>(boxes[0].max.x()), WithinAbs(50., 0.3));
    CHECK_THAT(unscaled<double>(boxes[1].max.x()), WithinAbs(77.8, 0.3));
    CHECK_THAT(unscaled<double>(boxes[2].max.x()), WithinAbs(77.8, 0.3));
}

// The infill reaches over the end of a line as it does over the walls, but never into a gap left empty.
TEST_CASE("Infill overlaps the end of a gap fill line beside it", "[GapFillThresholds]")
{
    ExPolygon wedge;
    wedge.contour.points = { Point::new_scale(0., -0.5), Point::new_scale(100., -5.), Point::new_scale(100., 5.), Point::new_scale(0., 0.5) };
    GapFillThresholds thresholds = percent_thresholds(20., 200.);
    GapFillByThreshold plain, overlapped;
    gap_fill_by_threshold({ wedge }, {}, thresholds, plain);
    thresholds.overlap = scaled<double>(1.5);
    gap_fill_by_threshold({ wedge }, {}, thresholds, overlapped);
    CHECK(overlapped.lines == plain.lines);
    const BoundingBox before = get_extents(plain.covered);
    const BoundingBox after  = get_extents(overlapped.covered);
    CHECK_THAT(unscaled<double>(before.max.x() - after.max.x()), WithinAbs(1.5, 0.1));
    CHECK(before.min.x() == after.min.x());
}

// A handle that runs into a wide head: the gap fill ends where the head begins and takes nothing of its room.
TEST_CASE("Gap fill leaves the wide room it runs into to the infill", "[GapFillThresholds]")
{
    ExPolygon key;
    key.contour.points = { Point::new_scale(0., 0.), Point::new_scale(50., 0.), Point::new_scale(50., -20.), Point::new_scale(90., -20.),
                           Point::new_scale(90., 25.), Point::new_scale(50., 25.), Point::new_scale(50., 5.), Point::new_scale(0., 5.) };
    GapFillByThreshold out;
    gap_fill_by_threshold({ key }, {}, percent_thresholds(0., 100.), out);
    REQUIRE(out.lines.size() == 1);
    CHECK_THAT(unscaled<double>(get_extents(out.covered).min.x()), WithinAbs(0., 0.05));
    CHECK_THAT(unscaled<double>(get_extents(out.covered).max.x()), WithinAbs(50., 1.));
}

// An L: the room is wider at the bend, which must not cut the line in two or leave infill there.
TEST_CASE("Gap fill runs through a bend", "[GapFillThresholds]")
{
    ExPolygon bend;
    bend.contour.points = { Point::new_scale(0., 0.), Point::new_scale(60., 0.), Point::new_scale(60., 5.5),
                            Point::new_scale(5.5, 5.5), Point::new_scale(5.5, 60.), Point::new_scale(0., 60.) };
    GapFillByThreshold out;
    gap_fill_by_threshold({ bend }, {}, percent_thresholds(0., 100.), out);
    REQUIRE(out.lines.size() == 1);
    CHECK(unscaled<double>(out.lines.front().length()) > 100.);
}
