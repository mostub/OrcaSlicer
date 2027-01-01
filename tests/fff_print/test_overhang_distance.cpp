#include <catch2/catch_message.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <catch2/matchers/catch_matchers.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include "libslic3r/BeckhoffCode.hpp"
#include "libslic3r/BoundingBox.hpp"
#include "libslic3r/ClipperUtils.hpp"
#include "libslic3r/Config.hpp"
#include "libslic3r/ExPolygon.hpp"
#include "libslic3r/ExtrusionEntity.hpp"
#include "libslic3r/ExtrusionEntityCollection.hpp"
#include "libslic3r/Geometry.hpp"
#include "libslic3r/Layer.hpp"
#include "libslic3r/Model.hpp"
#include "libslic3r/OverhangDistance.hpp"
#include "libslic3r/Point.hpp"
#include "libslic3r/Polygon.hpp"
#include "libslic3r/Print.hpp"
#include "libslic3r/PrintConfig.hpp"
#include "libslic3r/TriangleMesh.hpp"
#include "libslic3r/libslic3r.h"

#include "test_helpers.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <initializer_list>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

using namespace Slic3r;
using namespace Slic3r::Test;
using Catch::Matchers::WithinAbs;

namespace {

constexpr double distance     = 0.8;
constexpr double layer_height = 0.5;

TriangleMesh block(double x0, double y0, double z0, double x1, double y1, double z1)
{
    TriangleMesh mesh = make_cube(x1 - x0, y1 - y0, z1 - z0);
    mesh.translate(float(x0), float(y0), float(z0));
    return mesh;
}

DynamicPrintConfig limited_config(std::initializer_list<ConfigBase::SetDeserializeItem> items = {})
{
    DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
    config.set_deserialize_strict({
        {"limit_overhang_distance", "1"},
        {"overhang_distance", distance},
        {"layer_height", layer_height},
        {"initial_layer_print_height", layer_height},
        {"nozzle_diameter", "1"},
        {"line_width", "1"},
        {"outer_wall_line_width", "1"},
        {"inner_wall_line_width", "1"},
        {"initial_layer_line_width", "1"},
        {"wall_loops", "1"},
        {"skirt_loops", "0"},
        {"brim_type", "no_brim"},
        {"elefant_foot_compensation", "0"},
        {"xy_hole_compensation", "0"},
        {"xy_contour_compensation", "0"},
    });
    config.set_deserialize_strict(items);
    return config;
}

struct Part
{
    TriangleMesh    mesh;
    ModelVolumeType type{ModelVolumeType::MODEL_PART};
    int             wall_loops{0}; // A region of its own if above 0.
};

// Slices one object of the parts, which stays where it is in Z.
void slice_parts(Print &print, Model &model, std::vector<Part> parts, const DynamicPrintConfig &config,
                 const std::vector<std::pair<t_layer_height_range, double>> &layer_heights = {})
{
    ModelObject *object = model.add_object();
    object->name = "body";
    for (Part &part : parts) {
        ModelVolume *volume = object->add_volume(std::move(part.mesh), part.type, false);
        if (part.wall_loops > 0)
            volume->config.set("wall_loops", part.wall_loops);
    }
    for (const auto &[range, height] : layer_heights) {
        ModelConfig range_config;
        range_config.set("layer_height", height);
        object->layer_config_ranges[range].assign_config(std::move(range_config));
    }
    object->add_instance()->set_offset(Vec3d(100., 100., 0.));
    print.apply(model, config);
    print.set_status_silent();
    print.process();
}

// A column of 10 x 10 mm up to z = 2, and on it a slab that reaches 10 mm further in X.
std::vector<Part> slab_on_column(double top = 10.)
{
    std::vector<Part> parts;
    parts.push_back({block(0., 0., 0., 10., 10., 2.)});
    parts.push_back({block(0., 0., 2., 20., 10., top)});
    return parts;
}

ExPolygons slices_of(const Layer &layer)
{
    ExPolygons out;
    for (const LayerRegion *region : layer.regions())
        append(out, to_expolygons(region->slices.surfaces));
    return out;
}

double width(const Layer &layer) { return unscaled(get_extents(slices_of(layer)).size().x()); }

// The area of all layers that lies further than the distance outside of the layer below, in mm2.
double area_beyond_limit(const PrintObject &object, double limit = distance)
{
    double beyond = 0.;
    for (size_t i = 1; i < object.layer_count(); ++i)
        beyond += area(diff_ex(slices_of(*object.get_layer(int(i))), offset_ex(object.get_layer(int(i - 1))->lslices, scaled<float>(limit + 1e-3), jtRound, scale_(1e-4))));
    return beyond * SCALING_FACTOR * SCALING_FACTOR;
}

} // namespace

TEST_CASE("The layers of an overhang end the overhang distance further out each, up to the model", "[OverhangDistance]")
{
    Print print;
    Model model;
    slice_parts(print, model, slab_on_column(), limited_config());
    const PrintObject &object = *print.objects().front();
    REQUIRE(object.layer_count() == 20);
    const int column_layers = 4;
    for (int i = 0; i < 20; ++i) {
        CAPTURE(i);
        CHECK_THAT(width(*object.get_layer(i)), WithinAbs(std::min(20., 10. + distance * std::max(0, i - column_layers + 1)), 1e-4));
    }
    CHECK_THAT(area_beyond_limit(object), WithinAbs(0., 1e-6));
}

TEST_CASE("Without the limit the overhang distance changes nothing", "[OverhangDistance]")
{
    Print print;
    Model model;
    slice_parts(print, model, slab_on_column(), limited_config({{"limit_overhang_distance", "0"}}));
    const PrintObject &object = *print.objects().front();
    REQUIRE(object.layer_count() == 20);
    CHECK_THAT(width(*object.get_layer(3)), WithinAbs(10., 1e-4));
    CHECK_THAT(width(*object.get_layer(4)), WithinAbs(20., 1e-4));
}

TEST_CASE("The overhang distance does not depend on the height of the layers", "[OverhangDistance]")
{
    Print print;
    Model model;
    slice_parts(print, model, slab_on_column(), limited_config(), {{{2., 4.}, 0.25}});
    const PrintObject &object = *print.objects().front();
    size_t thin = 0;
    for (size_t i = 1; i < object.layer_count(); ++i) {
        const Layer &layer = *object.get_layer(int(i));
        const Layer &below = *object.get_layer(int(i - 1));
        CAPTURE(i, layer.height);
        if (layer.height < 0.3)
            ++thin;
        if (width(layer) > width(below) + 1e-4 && width(layer) < 20. - 1e-4)
            CHECK_THAT(width(layer) - width(below), WithinAbs(distance, 1e-4));
    }
    CHECK(thin == 8);
    CHECK_THAT(area_beyond_limit(object), WithinAbs(0., 1e-6));
}

TEST_CASE("A blind hole closes by the overhang distance per layer", "[OverhangDistance]")
{
    Print print;
    Model model;
    std::vector<Part> parts;
    parts.push_back({block(0., 0., 0., 30., 30., 8.)});
    parts.push_back({block(10., 10., -1., 20., 20., 2.), ModelVolumeType::NEGATIVE_VOLUME});
    slice_parts(print, model, std::move(parts), limited_config());
    const PrintObject &object = *print.objects().front();
    for (int i = 4; i < 12; ++i) {
        CAPTURE(i);
        const ExPolygons &slices = object.get_layer(i)->lslices;
        REQUIRE(slices.size() == 1);
        const double left = 10. - 2. * distance * (i - 3);
        if (left > 0.) {
            REQUIRE(slices.front().holes.size() == 1);
            CHECK_THAT(unscaled(get_extents(slices.front().holes.front()).size().x()), WithinAbs(left, 1e-4));
        } else
            CHECK(slices.front().holes.empty());
    }
}

TEST_CASE("A shape that gets smaller is sliced as without the limit", "[OverhangDistance]")
{
    const char *limit = GENERATE("0", "1");
    CAPTURE(limit);
    Print print;
    init_and_process_print({TestMesh::pyramid}, print, limited_config({{"limit_overhang_distance", limit}}));
    Print unlimited;
    init_and_process_print({TestMesh::pyramid}, unlimited, limited_config({{"limit_overhang_distance", "0"}}));
    const PrintObject &object = *print.objects().front();
    REQUIRE(object.layer_count() == unlimited.objects().front()->layer_count());
    for (int i = 0; i < int(object.layer_count()); ++i)
        CHECK(slices_of(*object.get_layer(i)) == slices_of(*unlimited.objects().front()->get_layer(i)));
}

TEST_CASE("No compensation moves a wall past the overhang distance", "[OverhangDistance]")
{
    Print print;
    Model model;
    std::vector<Part> parts = slab_on_column();
    parts.push_back({block(3., 3., -1., 7., 7., 5.), ModelVolumeType::NEGATIVE_VOLUME});
    slice_parts(print, model, std::move(parts), limited_config({
        {"xy_hole_compensation", GENERATE("0.2", "-0.2")},
        {"xy_contour_compensation", "0.3"},
        {"xy_slope_compensation_100", "0.3"},
        {"xy_slope_compensation_175", "0.6"},
        {"xy_slope_compensation_250", "0.6"},
        {"elefant_foot_compensation", "0.3"},
        {"elefant_foot_compensation_layers", "3"},
    }));
    const PrintObject &object = *print.objects().front();
    CHECK(object.layer_count() == 20);
    CHECK_THAT(area_beyond_limit(object), WithinAbs(0., 1e-6));
    // The contour compensation still applies where it does not reach too far.
    CHECK_THAT(width(*object.get_layer(3)), WithinAbs(10.6, 1e-3));
}

TEST_CASE("All regions of the layer below carry a layer", "[OverhangDistance]")
{
    Print print;
    Model model;
    std::vector<Part> parts;
    // Two columns side by side in regions of their own, and a slab of the second region on both.
    parts.push_back({block(0., 0., 0., 5., 10., 2.), ModelVolumeType::MODEL_PART, 1});
    parts.push_back({block(5., 0., 0., 10., 10., 2.), ModelVolumeType::MODEL_PART, 2});
    parts.push_back({block(0., 0., 2., 7., 10., 10.), ModelVolumeType::MODEL_PART, 1});
    parts.push_back({block(7., 0., 2., 20., 10., 10.), ModelVolumeType::MODEL_PART, 2});
    slice_parts(print, model, std::move(parts), limited_config());
    const PrintObject &object = *print.objects().front();
    REQUIRE(object.num_printing_regions() == 2);
    for (int i = 4; i < 10; ++i) {
        CAPTURE(i);
        CHECK_THAT(width(*object.get_layer(i)), WithinAbs(10. + distance * (i - 3), 1e-3));
        CHECK_THAT(area(union_ex(slices_of(*object.get_layer(i)))) * SCALING_FACTOR * SCALING_FACTOR, WithinAbs(10. * (10. + distance * (i - 3)), 0.6));
    }
    CHECK_THAT(area_beyond_limit(object), WithinAbs(0., 1e-3));
}

TEST_CASE("A part that starts in the air is not printed, with supports either", "[OverhangDistance]")
{
    Print print;
    Model model;
    std::vector<Part> parts;
    parts.push_back({block(0., 0., 0., 10., 10., 4.)});
    parts.push_back({block(20., 0., 2., 30., 10., 10.)});
    slice_parts(print, model, std::move(parts), limited_config({{"enable_support", GENERATE("0", "1")}}));
    const PrintObject &object = *print.objects().front();
    CHECK(object.layer_count() == 8);
    CHECK_THAT(width(*object.get_layer(7)), WithinAbs(10., 1e-4));
}

TEST_CASE("Supports are generated for the cut shape", "[OverhangDistance]")
{
    Print print;
    Model model;
    slice_parts(print, model, slab_on_column(), limited_config({{"enable_support", "1"}, {"support_type", "normal(auto)"}, {"support_threshold_angle", "80"}, {"raft_layers", GENERATE("0", "2")}}));
    const PrintObject &object = *print.objects().front();
    CHECK(object.layer_count() == 20);
    CHECK_THAT(width(*object.get_layer(4)), WithinAbs(10. + distance, 1e-4));
    CHECK_FALSE(object.support_layers().empty());
}

TEST_CASE("A spiral vase is not cut", "[OverhangDistance]")
{
    Print print;
    Model model;
    slice_parts(print, model, slab_on_column(), limited_config({{"spiral_mode", "1"}, {"sparse_infill_density", "0%"}, {"top_shell_layers", "0"}, {"bottom_shell_layers", "1"}}));
    CHECK_THAT(width(*print.objects().front()->get_layer(4)), WithinAbs(20., 1e-4));
}

TEST_CASE("Overhangs made printable from below come before the limit", "[OverhangDistance]")
{
    // Material added below at 45 degrees grows by 0.5 mm per layer, within the distance, so nothing of the slab is lost.
    Print print;
    Model model;
    std::vector<Part> parts;
    parts.push_back({block(0., 0., 0., 10., 10., 8.)});
    parts.push_back({block(0., 0., 8., 13., 10., 10.)});
    slice_parts(print, model, std::move(parts), limited_config({{"make_overhang_printable", "1"}, {"make_overhang_printable_angle", "45"}}));
    const PrintObject &object = *print.objects().front();
    CHECK_THAT(width(*object.get_layer(16)), WithinAbs(13., 1e-3));
    CHECK_THAT(area_beyond_limit(object), WithinAbs(0., 1e-6));
}

TEST_CASE("Walls that need more room than a narrow part has keep within the overhang distance", "[OverhangDistance]")
{
    const bool cut = GENERATE(false, true);
    CAPTURE(cut);
    // The arm is 1.5 mm wide, too narrow for the two lines of its outline, and grows for them.
    std::vector<Part> parts;
    parts.push_back({block(0., 0., 0., 10., 10., 10.)});
    parts.push_back({block(5., 4., 2., 20., 5.5, 10.)});
    Print print;
    Model model;
    slice_parts(print, model, std::move(parts), limited_config({{"limit_overhang_distance", cut ? "1" : "0"}, {"wall_generator", "classic"}}));

    const PrintObject  &object = *print.objects().front();
    std::vector<double> ends;
    double              widest = 0.;
    for (const Layer *layer : object.layers()) {
        Points points;
        for (const LayerRegion *region : layer->regions())
            for (const ExtrusionEntity *entity : region->perimeters.flatten().entities)
                entity->collect_points(points);
        const BoundingBox walls = get_extents(points);
        ends.emplace_back(unscaled(walls.max.x() - walls.min.x()));
        Points arm;
        for (const Point &point : points)
            if (point.x() > walls.min.x() + scaled<coord_t>(11.))
                arm.emplace_back(point);
        if (!arm.empty())
            widest = std::max(widest, unscaled(get_extents(arm).size().y()));
    }
    REQUIRE(ends.size() == 20);
    // The lines at the sides of the arm are further apart than the model leaves room for.
    CHECK(widest > 0.6);
    double step = 0.;
    for (size_t i = 1; i < ends.size(); ++i)
        step = std::max(step, ends[i] - ends[i - 1]);
    if (cut)
        CHECK(step <= distance + 0.01);
    else
        CHECK(step > 9.);
}

namespace {

// What the lines of a layer cover, with their round ends.
void append_covered(Polygons &covered, const ExtrusionEntityCollection &lines)
{
    for (const ExtrusionEntity *entity : lines.flatten().entities) {
        ExtrusionPaths paths;
        if (const auto *loop = dynamic_cast<const ExtrusionLoop *>(entity))
            paths = loop->paths;
        else if (const auto *multi_path = dynamic_cast<const ExtrusionMultiPath *>(entity))
            paths = multi_path->paths;
        else if (const auto *path = dynamic_cast<const ExtrusionPath *>(entity))
            paths = {*path};
        for (const ExtrusionPath &path : paths)
            append(covered, offset(path.polyline.to_polyline(), scaled<float>(0.5 * path.width), jtRound, scale_(1e-3), etOpenRound));
    }
}

ExPolygons printed(const Layer &layer)
{
    Polygons covered;
    for (const LayerRegion *region : layer.regions()) {
        append_covered(covered, region->perimeters);
        append_covered(covered, region->thin_fills);
        append_covered(covered, region->fills);
    }
    return union_ex(covered);
}

double mm2(const ExPolygons &expolygons) { return area(expolygons) * SCALING_FACTOR * SCALING_FACTOR; }

// A frame that starts in the air beside a block, its bars `bar` mm wide: two arms go out from the block, turn round the
// corners and meet in the middle of the far bar.
std::vector<Part> frame_beside_block(double bar)
{
    std::vector<Part> parts;
    parts.push_back({block(0., 0., 0., 10., 14., 16.)});
    parts.push_back({block(9., 0., 2., 20., bar, 16.)});
    parts.push_back({block(9., 14. - bar, 2., 20., 14., 16.)});
    parts.push_back({block(20. - bar, 0., 2., 20., 14., 16.)});
    return parts;
}

} // namespace

TEST_CASE("The arms of a ring in the air are printed layer by layer and meet without a trace beside them", "[OverhangDistance]")
{
    // Two lines short of room, and one line wider than the bar, as that of 3 mm in an arch of 2.4 mm.
    const double bar = GENERATE(1.8, 0.8);
    CAPTURE(bar);
    Print print;
    Model model;
    slice_parts(print, model, frame_beside_block(bar), limited_config({{"wall_generator", "classic"}}));
    const PrintObject &object = *print.objects().front();
    REQUIRE(object.layer_count() == 32);

    const ExPolygons whole = slices_of(*object.get_layer(31));
    REQUIRE(whole.size() == 1);
    REQUIRE(whole.front().holes.size() == 1);
    // A single line reaches out of a bar narrower than itself on both sides, and lines short of room move apart, a little
    // further around the tip of an arm.
    const ExPolygons around = offset_ex(whole, scaled<float>(0.55));
    // Beside the block, whose infill is no concern here.
    const BoundingBox box = get_extents(whole);
    const Polygons    arms{BoundingBox(Point(box.min.x() + scaled<coord_t>(12.5), box.min.y()), box.max).inflated(scaled<coord_t>(2.)).polygon()};
    ExPolygons       below;
    int              closed = -1;
    for (int i = 0; i < 32; ++i) {
        CAPTURE(i);
        const Layer     &layer = *object.get_layer(i);
        const ExPolygons lines = printed(layer);
        CHECK_THAT(mm2(diff_ex(intersection_ex(lines, arms), around)), WithinAbs(0., 0.01));
        if (i > 0) {
            CHECK_THAT(mm2(opening_ex(diff_ex(intersection_ex(lines, arms), offset_ex(below, scaled<float>(distance + 0.1), jtRound, scale_(1e-3))), scaled<float>(0.01))), WithinAbs(0., 0.01));
            // Every arm has its line, which ends at most two and a half line widths before it.
            CHECK(mm2(diff_ex(intersection_ex(layer.lslices, arms), offset_ex(lines, scaled<float>(2.5)))) < 0.01);
        }
        if (closed < 0 && layer.lslices.front().holes.size() == 1)
            closed = i;
        below = lines;
    }
    CHECK(closed > 15);
}

TEST_CASE("The line of a contour does not run through a hole further out than the overhang distance", "[OverhangDistance]")
{
    const bool cut = GENERATE(false, true);
    CAPTURE(cut);
    // A square hole in a frame, whose wall is 1.6 mm wide on one side from z = 2 on. A line of 3 mm along the contour
    // reaches 1.4 mm into the hole there, over a layer that ends at the hole.
    std::vector<Part> parts;
    parts.push_back({block(0., 0., 0., 7., 28., 6.)});
    parts.push_back({block(6., 0., 0., 21., 7., 6.)});
    parts.push_back({block(6., 21., 0., 21., 28., 6.)});
    parts.push_back({block(21., 0., 0., 28., 28., 2.)});
    parts.push_back({block(20.9, 0., 2., 22.6, 28., 6.)});
    Print print;
    Model model;
    slice_parts(print, model, std::move(parts), limited_config({{"limit_overhang_distance", cut ? "1" : "0"}, {"wall_generator", "classic"}, {"nozzle_diameter", "3"},
        {"line_width", "3"}, {"outer_wall_line_width", "3"}, {"inner_wall_line_width", "3"}, {"initial_layer_line_width", "3"}}));
    const PrintObject &object = *print.objects().front();
    REQUIRE(object.layer_count() == 12);
    for (int i = 4; i < 12; ++i) {
        CAPTURE(i);
        const Layer      &layer = *object.get_layer(i);
        const BoundingBox slices = get_extents(slices_of(layer));
        // The middle of the narrow side, from the hole inwards.
        const BoundingBox side(Point(slices.max.x() - scaled<coord_t>(5.), slices.center().y() - scaled<coord_t>(2.)), Point(slices.max.x() + scaled<coord_t>(2.), slices.center().y() + scaled<coord_t>(2.)));
        const BoundingBox lines = get_extents(intersection_ex(printed(layer), Polygons{side.polygon()}));
        const double      in_hole = unscaled(slices.max.x() - lines.min.x()) - 1.6;
        // From the second layer on it rests on the line the hole got in the first.
        CHECK_THAT(in_hole, WithinAbs(cut && i == 4 ? 0.7 : 1.4, 0.05));
    }
}

namespace {

// Lines of 3 mm in layers of 0.5 mm, a single wall and solid inside.
DynamicPrintConfig wide_line_config(bool cut = true)
{
    return limited_config({{"limit_overhang_distance", cut ? "1" : "0"}, {"wall_generator", "classic"}, {"nozzle_diameter", "3"}, {"line_width", "3"},
        {"outer_wall_line_width", "3"}, {"inner_wall_line_width", "3"}, {"initial_layer_line_width", "3"}, {"internal_solid_infill_line_width", "3"},
        {"top_surface_line_width", "3"}, {"sparse_infill_line_width", "3"}, {"sparse_infill_density", "100%"}});
}

// A block turned about its corner at x0, y0.
TriangleMesh turned_block(double x0, double y0, double z0, double length, double width, double z1, double degrees)
{
    TriangleMesh mesh = make_cube(length, width, z1 - z0);
    mesh.rotate_z(float(Geometry::deg2rad(degrees)));
    mesh.translate(float(x0), float(y0), float(z0));
    return mesh;
}

// An upright tube, or a part of it between two blocks.
std::vector<Part> tube(double x, double y, double inner, double outer, double z0, double z1)
{
    TriangleMesh wall = make_cylinder(outer, z1 - z0, PI / 60.);
    TriangleMesh bore = make_cylinder(inner, z1 - z0 + 2., PI / 60.);
    wall.translate(float(x), float(y), float(z0));
    bore.translate(float(x), float(y), float(z0 - 1.));
    std::vector<Part> parts;
    parts.push_back({std::move(wall)});
    parts.push_back({std::move(bore), ModelVolumeType::NEGATIVE_VOLUME});
    return parts;
}

// The furthest any finished line, of the walls or the fill, sticks out over those of the layer below, and how many lines
// touch none of them.
struct Overhang
{
    double furthest{0.};
    int    layer{-1};
    int    free{0};
};

Overhang overhang_of_lines(const PrintObject &object)
{
    Overhang   out;
    ExPolygons below;
    for (size_t i = 0; i < object.layer_count(); ++i) {
        const Layer &layer = *object.get_layer(int(i));
        ExPolygons   lines = printed(layer);
        if (i > 0) {
            for (double reach = distance + 0.02; !diff_ex(lines, offset_ex(below, scaled<float>(reach), jtRound, scale_(1e-3))).empty(); reach += 0.1)
                if (reach > out.furthest) {
                    out.furthest = reach;
                    out.layer    = int(i);
                }
            for (const LayerRegion *region : layer.regions())
                for (const ExtrusionEntity *entity : region->perimeters.flatten().entities) {
                    Polygons line;
                    entity->polygons_covered_by_width(line, 0.f);
                    if (intersection_ex(below, line).empty())
                        ++out.free;
                }
        }
        // The gaps the fill leaves deep inside a block are those of any other part.
        append(lines, offset_ex(layer.lslices, -scaled<float>(3.)));
        below = union_ex(lines);
    }
    return out;
}

// What of the slices of a layer no line covers, apart from slivers and corners, in mm2.
double bare_area(const Layer &layer)
{
    return mm2(opening_ex(diff_ex(layer.lslices, printed(layer)), scaled<float>(0.9)));
}

std::vector<std::string> warnings_of(const PrintObject &object, PrintObjectStep step)
{
    std::vector<std::string> messages;
    for (const auto &warning : object.step_state_with_warnings(step).warnings)
        if (warning.current)
            messages.emplace_back(warning.message);
    return messages;
}

} // namespace

TEST_CASE("Every line rests on the lines below it", "[OverhangDistance]")
{
    std::vector<Part> parts;
    const std::string shape = GENERATE("ring in the air", "wide ring in the air", "rings side by side", "narrow arch", "notch between arms",
                                       "arm turning a corner");
    CAPTURE(shape);
    parts.push_back({block(-12., -14., 0., 0., 14., 30.)});
    if (shape == "ring in the air") {
        for (Part &part : tube(9., 0., 7., 11.5, 3., 30.))
            parts.push_back(std::move(part));
    } else if (shape == "wide ring in the air") {
        for (Part &part : tube(11., 0., 6.5, 12., 3., 30.))
            parts.push_back(std::move(part));
    } else if (shape == "rings side by side") {
        // Four arms that meet where the rings do.
        for (const double y : {-9., 9.})
            parts.push_back({tube(11., y, 5., 11., 3., 30.).front()});
        for (const double y : {-9., 9.})
            parts.push_back(tube(11., y, 5., 11., 3., 30.).back());
    } else if (shape == "narrow arch") {
        // Narrower than a line, between two blocks.
        parts.push_back({block(24., -14., 0., 36., 14., 30.)});
        for (Part &part : tube(12., 0., 11., 13.4, 3., 30.))
            parts.push_back(std::move(part));
        parts.push_back({block(0., -14., -1., 24., 0., 31.), ModelVolumeType::NEGATIVE_VOLUME});
    } else if (shape == "notch between arms") {
        parts.push_back({turned_block(-1., 2., 3., 22., 4., 30., -14.)});
        parts.push_back({turned_block(-1., -6., 3., 22., 4., 30., 14.)});
    } else {
        // Room for two lines that are pushed apart.
        parts.push_back({block(-1., -3., 3., 16., 2., 30.)});
        parts.push_back({turned_block(13., -3., 3., 14., 5., 30., 55.)});
    }
    Print print;
    Model model;
    slice_parts(print, model, std::move(parts), wide_line_config());
    const PrintObject &object   = *print.objects().front();
    const Overhang     overhang = overhang_of_lines(object);
    REQUIRE(object.layer_count() == 60);
    INFO("layer " << overhang.layer);
    CHECK(overhang.furthest == 0.);
    CHECK(overhang.free == 0);
    // All of the shape is there in the end.
    CHECK(bare_area(*object.get_layer(59)) < 0.5);
}

TEST_CASE("The line of a contour runs through only at the holes where it rests on the layer below", "[OverhangDistance]")
{
    // Two holes, each with a wall of 1.6 mm to the right edge. At the first the wall is as narrow from the bed on, at the
    // second the block below it ends at the hole.
    std::vector<Part> parts;
    parts.push_back({block(0., 0., 0., 7., 49., 6.)});
    for (const double y : {0., 21., 42.})
        parts.push_back({block(6., y, 0., 22.6, y + 7., 6.)});
    parts.push_back({block(21., 6., 0., 22.6, 22., 6.)});
    parts.push_back({block(21., 27., 0., 28., 49., 2.)});
    parts.push_back({block(21., 27., 2., 22.6, 43., 6.)});
    const bool cut = GENERATE(false, true);
    CAPTURE(cut);
    Print print;
    Model model;
    slice_parts(print, model, std::move(parts), wide_line_config(cut));
    const PrintObject &object = *print.objects().front();
    REQUIRE(object.layer_count() == 12);
    for (int i = 4; i < 12; ++i) {
        CAPTURE(i);
        const Layer      &layer  = *object.get_layer(i);
        const BoundingBox slices = get_extents(slices_of(layer));
        auto reach_into_hole = [&](double y) {
            const BoundingBox side(Point(slices.max.x() - scaled<coord_t>(5.), slices.min.y() + scaled<coord_t>(y - 2.)),
                                   Point(slices.max.x() + scaled<coord_t>(2.), slices.min.y() + scaled<coord_t>(y + 2.)));
            return unscaled(slices.max.x() - get_extents(intersection_ex(printed(layer), Polygons{side.polygon()})).min.x()) - 1.6;
        };
        CHECK_THAT(reach_into_hole(14.), WithinAbs(1.4, 0.05));
        // From the second layer on it rests on the line the hole got in the first.
        CHECK_THAT(reach_into_hole(35.), WithinAbs(cut && i == 4 ? 0.7 : 1.4, 0.05));
    }
    if (cut)
        CHECK(overhang_of_lines(object).furthest == 0.);
}

TEST_CASE("An island on the corner of the layer below gets a line at once", "[OverhangDistance]")
{
    // The column, two lines wide, rests on 1.7 x 1.9 mm of the plate, less than one. Without a line there it would start in the
    // air.
    std::vector<Part> parts;
    parts.push_back({block(0., 0., 0., 30., 30., 3.)});
    parts.push_back({block(-4.3, -4.1, 3., 1.7, 1.9, 20.)});
    Print print;
    Model model;
    slice_parts(print, model, std::move(parts), wide_line_config());
    const PrintObject &object = *print.objects().front();
    REQUIRE(object.layer_count() == 40);
    CHECK_FALSE(printed(*object.get_layer(6)).empty());
    const Overhang overhang = overhang_of_lines(object);
    INFO("layer " << overhang.layer);
    CHECK(overhang.furthest == 0.);
    CHECK(overhang.free == 0);
    CHECK(bare_area(*object.get_layer(39)) < 0.5);
}

TEST_CASE("Arms that get no closer are let together", "[OverhangDistance]")
{
    // Two arms with round ends in a bar, 1.2 mm apart.
    const ExPolygons bar{ExPolygon(BoundingBox(Point::new_scale(-20., -3.), Point::new_scale(20., 3.)).polygon())};
    ExPolygons       arms;
    for (const double side : {-1., 1.}) {
        Polygon end = make_circle(scaled<double>(3.), scaled<double>(0.01));
        end.translate(Point::new_scale(side * 3.6, 0.));
        const BoundingBox arm(Point::new_scale(std::min(side * 3.6, side * 20.), -3.), Point::new_scale(std::max(side * 3.6, side * 20.), 3.));
        append(arms, union_ex(Polygons{end, arm.polygon()}));
    }
    REQUIRE(arms.size() == 2);
    const ExPolygons room = OverhangDistance::grow(arms, distance);
    ExPolygons       necks, again;
    // The notch beside the connection is too deep for a line.
    CHECK(OverhangDistance::limit(bar, arms, room, distance, 3., {}, &necks).size() == 2);
    REQUIRE(necks.size() >= 1);
    // The layer below had the same connection taken out.
    const ExPolygons together = OverhangDistance::limit(bar, arms, room, distance, 3., necks, &again);
    CHECK(together.size() == 1);
    CHECK(mm2(diff_ex(together, room)) < 0.01);
    CHECK_FALSE(again.empty());
    // One taken out somewhere else does not count.
    for (ExPolygon &neck : necks)
        neck.translate(scaled<coord_t>(10.), 0);
    CHECK(OverhangDistance::limit(bar, arms, room, distance, 3., necks, &again).size() == 2);
}

TEST_CASE("A hollow that does not close by itself is bridged", "[OverhangDistance]")
{
    // The foot has no room for a line inside its walls. The line inside those of the block that grows out of it is as wide as the
    // hollow and reaches out further than the distance on both sides.
    std::vector<Part> parts;
    parts.push_back({block(0., 0., 0., 6.6, 9.2, 3.)});
    parts.push_back({block(0., 0., 3., 16., 9.2, 15.)});
    const bool cut = GENERATE(false, true);
    CAPTURE(cut);
    Print print;
    Model model;
    slice_parts(print, model, std::move(parts), wide_line_config(cut));
    const PrintObject &object = *print.objects().front();
    REQUIRE(object.layer_count() == 30);
    // The block has its full length after 12 layers.
    for (int i = 20; i < 30; ++i) {
        CAPTURE(i);
        CHECK(bare_area(*object.get_layer(i)) < 0.5);
    }
}

TEST_CASE("Lines the overhang distance leaves out are reported with their layers", "[OverhangDistance]")
{
    const bool cut = GENERATE(false, true);
    CAPTURE(cut);
    Print print;
    Model model;
    std::vector<Part> parts;
    // A bow along the edge of a block whose lines reach far over the block below.
    parts.push_back({block(0., 0., 0., 20., 20., 4.)});
    parts.push_back({block(19.95, 0., 2., 20.3, 20., 4.)});
    parts.push_back({block(0., 0., 4., 20.3, 1.7, 8.)});
    parts.push_back({block(0., 18.3, 4., 20.3, 20., 8.)});
    parts.push_back({block(19.5, 0., 4., 20.3, 20., 8.)});
    slice_parts(print, model, std::move(parts), wide_line_config(cut));
    const std::vector<std::string> messages = warnings_of(*print.objects().front(), posInfill);
    CAPTURE(messages);
    if (cut)
        CHECK(std::any_of(messages.begin(), messages.end(), [](const std::string &message) { return message.find("Lines of object body") == 0 && message.find("Layers: ") != std::string::npos; }));
    else
        CHECK(messages.empty());
}

TEST_CASE("Slicing tells how much of an object the overhang distance cut off", "[OverhangDistance]")
{
    const bool cut = GENERATE(false, true);
    CAPTURE(cut);
    Print print;
    Model model;
    // The slab loses 9.2, 8.4 ... 0.4 mm of its overhang, 10 mm deep and a layer high: 57.6 x 5 = 288 mm3 of 1800 mm3.
    slice_parts(print, model, slab_on_column(), limited_config({{"limit_overhang_distance", cut ? "1" : "0"}}));
    std::vector<std::string> messages;
    for (const auto &warning : print.objects().front()->step_state_with_warnings(posSlice).warnings)
        if (warning.current)
            messages.emplace_back(warning.message);
    if (cut)
        CHECK(messages == std::vector<std::string>{"The overhang distance cut off 288 mm³ of object body, which is 16.0% of its volume."});
    else
        CHECK(messages.empty());
}

TEST_CASE("Beckhoff code of a cut part keeps its format", "[OverhangDistance]")
{
    Print print;
    Model model;
    slice_parts(print, model, slab_on_column(), limited_config({{"gcode_flavor", "beckhoffcode"}, {"machine_start_gcode", ""}, {"machine_end_gcode", ""}}));
    std::istringstream generated(gcode(print));
    std::stringstream  lines;
    beckhoff_code_convert(generated, lines);
    size_t moves = 0;
    std::vector<std::string> unknown;
    for (std::string line; std::getline(lines, line);) {
        const std::string word = line.substr(0, line.find_first_of(" ;\r"));
        if (word == "G1" || word == "G2" || word == "G3")
            ++moves;
        else if (!word.empty() && word != "G90" && word != "M82" && word != "M30")
            unknown.emplace_back(word);
    }
    CHECK(moves > 100);
    CHECK(unknown == std::vector<std::string>());
}
