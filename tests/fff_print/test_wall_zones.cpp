#include <catch2/catch_message.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <catch2/matchers/catch_matchers.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include "libslic3r/BoundingBox.hpp"
#include "libslic3r/ClipperUtils.hpp"
#include "libslic3r/ExtrusionEntity.hpp"
#include "libslic3r/GCode/GCodeProcessor.hpp"
#include "libslic3r/GCodeReader.hpp"
#include "libslic3r/Layer.hpp"
#include "libslic3r/Model.hpp"
#include "libslic3r/Point.hpp"
#include "libslic3r/Print.hpp"
#include "libslic3r/PrintConfig.hpp"
#include "libslic3r/TriangleMesh.hpp"
#include "libslic3r/TriangleSelector.hpp"

#include "test_helpers.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <string>
#include <utility>
#include <vector>

using namespace Slic3r;
using namespace Slic3r::Test;
using Catch::Matchers::WithinAbs;
using Catch::Matchers::WithinRel;

namespace {

constexpr double layer_height = 0.2;
constexpr double wall_speed   = 60.; // mm/s
constexpr double box_height   = 2.;

// A 60 x 20 x 2 mm box, centered, whose front face at y = -10 is divided at x = 0.
TriangleMesh divided_box()
{
    const float h = float(box_height);
    return TriangleMesh(
        {
            {-30.f, -10.f, 0.f}, {0.f, -10.f, 0.f}, {30.f, -10.f, 0.f}, {30.f, 10.f, 0.f}, {-30.f, 10.f, 0.f},
            {-30.f, -10.f, h},   {0.f, -10.f, h},   {30.f, -10.f, h},   {30.f, 10.f, h},   {-30.f, 10.f, h},
        },
        {
            {0, 4, 1}, {1, 4, 3}, {1, 3, 2}, {5, 6, 9}, {6, 8, 9}, {6, 7, 8},
            {0, 1, 6}, {0, 6, 5}, {1, 2, 7}, {1, 7, 6}, {2, 3, 8}, {2, 8, 7}, {3, 4, 9}, {3, 9, 8}, {4, 0, 5}, {4, 5, 9},
        });
}

using Painter = std::function<EnforcerBlockerType(const Vec3f &center, const Vec3f &normal)>;

EnforcerBlockerType unpainted(const Vec3f &, const Vec3f &) { return EnforcerBlockerType::NONE; }

Painter front_right(EnforcerBlockerType color)
{
    return [color](const Vec3f &center, const Vec3f &normal) { return normal.y() < -0.9f && center.x() > 0.f ? color : EnforcerBlockerType::NONE; };
}

DynamicPrintConfig zone_config(std::initializer_list<ConfigBase::SetDeserializeItem> items = {})
{
    DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
    config.set_deserialize_strict({
        {"layer_height", layer_height},
        {"initial_layer_print_height", layer_height},
        {"wall_loops", "2"},
        {"outer_wall_speed", wall_speed},
        {"inner_wall_speed", wall_speed},
        {"enable_overhang_speed", "0"},
        {"slow_down_for_layer_cooling", "0"},
        {"slow_down_layers", "0"},
        {"skirt_loops", "0"},
        {"brim_type", "no_brim"},
        {"elefant_foot_compensation", "0"},
    });
    config.set_deserialize_strict(items);
    return config;
}

void slice_painted(Print &print, Model &model, TriangleMesh mesh, const Painter &paint, const DynamicPrintConfig &config)
{
    init_print(std::vector<TriangleMesh>{std::move(mesh)}, print, model, config, nullptr, false);
    ModelVolume &volume = *model.objects.front()->volumes.front();
    TriangleSelector selector(volume.mesh());
    const indexed_triangle_set &its = volume.mesh().its;
    const Vec3f middle = volume.mesh().bounding_box().center().cast<float>();
    const std::vector<Vec3f> normals = its_face_normals(its);
    for (size_t facet = 0; facet < its.indices.size(); ++facet) {
        const stl_triangle_vertex_indices &t = its.indices[facet];
        selector.set_facet(int(facet), paint((its.vertices[t[0]] + its.vertices[t[1]] + its.vertices[t[2]]) / 3.f - middle, normals[facet]));
    }
    volume.wall_zone_facets.set(selector);
    print.apply(model, config);
    print.set_status_silent();
}

std::string painted_gcode(TriangleMesh mesh, const Painter &paint, const DynamicPrintConfig &config)
{
    Print print;
    Model model;
    slice_painted(print, model, std::move(mesh), paint, config);
    return gcode(print);
}

// The G-code without the settings and the time of the slicing.
std::string moves_only(const std::string &gcode)
{
    std::string out;
    size_t      begin = 0;
    while (begin < gcode.size()) {
        const size_t end = std::min(gcode.find('\n', begin), gcode.size() - 1);
        const std::string line = gcode.substr(begin, end - begin + 1);
        if (line.rfind("; ", 0) != 0)
            out += line;
        begin = end + 1;
    }
    return out;
}

struct WallMove
{
    ExtrusionRole role;
    int           layer;
    Vec2d         a, b;
    double        z, e, speed;
    double        length() const { return (b - a).norm(); }
};

// The wall moves, with their positions relative to the middle of the walls.
std::vector<WallMove> wall_moves(const std::string &gcode, const DynamicPrintConfig &config)
{
    const std::string &role_tag  = GCodeProcessor::reserved_tag(GCodeProcessor::ETags::Role);
    const std::string &layer_tag = GCodeProcessor::reserved_tag(GCodeProcessor::ETags::Layer_Change);
    std::vector<WallMove> moves;
    ExtrusionRole role  = erNone;
    int           layer = 0;
    GCodeReader   parser;
    parser.apply_config(config);
    parser.parse_buffer(gcode, [&](GCodeReader &self, const GCodeReader::GCodeLine &line) {
        if (line.comment() == layer_tag)
            ++layer;
        else if (line.comment().find(role_tag) == 0)
            role = ExtrusionEntity::string_to_role(line.comment().substr(role_tag.size()));
        if (is_perimeter(role) && line.extruding(self) && line.dist_XY(self) > EPSILON)
            moves.push_back({role, layer, {self.x(), self.y()}, {line.new_X(self), line.new_Y(self)}, line.new_Z(self), line.dist_E(self), line.new_F(self) / 60.});
    });
    BoundingBoxf box;
    for (const WallMove &move : moves) {
        box.merge(move.a);
        box.merge(move.b);
    }
    for (WallMove &move : moves) {
        move.a -= box.center();
        move.b -= box.center();
    }
    return moves;
}

bool on_front(const WallMove &move) { return move.a.y() < -8. && move.b.y() < -8. && std::abs(move.a.y() - move.b.y()) < 0.01; }

double sum_of(const std::vector<WallMove> &moves, double (*value)(const WallMove &))
{
    double sum = 0.;
    for (const WallMove &move : moves)
        sum += value(move);
    return sum;
}

} // namespace

TEST_CASE("Painted walls print the same G-code at 100 percent", "[WallZones]")
{
    const char *overhang_speed = GENERATE("0", "1");
    const DynamicPrintConfig config = zone_config({{"enable_overhang_speed", overhang_speed}});
    const std::string plain   = painted_gcode(divided_box(), unpainted, config);
    const std::string painted = painted_gcode(divided_box(), front_right(EnforcerBlockerType::WALL_ZONE_GREEN), config);
    CHECK(moves_only(plain) == moves_only(painted));
}

TEST_CASE("A painted wall prints at its share of the speed from the border of the paint on", "[WallZones]")
{
    const auto [color, key] = GENERATE(table<EnforcerBlockerType, const char *>({
        {EnforcerBlockerType::WALL_ZONE_GREEN, "wall_zone_green_speed"},
        {EnforcerBlockerType::WALL_ZONE_BLUE, "wall_zone_blue_speed"},
        {EnforcerBlockerType::WALL_ZONE_RED, "wall_zone_red_speed"},
    }));
    const double share          = GENERATE(0.5, 2.);
    const char  *overhang_speed = GENERATE("0", "1");
    CAPTURE(key, share, overhang_speed);
    const DynamicPrintConfig config = zone_config({{"enable_overhang_speed", overhang_speed}, {key, share * 100.}});
    const std::string        output = painted_gcode(divided_box(), front_right(color), config);
    const std::vector<WallMove> moves = wall_moves(output, config);
    const std::vector<WallMove> plain = wall_moves(painted_gcode(divided_box(), unpainted, config), config);
    CHECK(output.find("\nG2 ") == std::string::npos);
    CHECK(output.find("\nG3 ") == std::string::npos);

    size_t painted = 0, border_points = 0;
    for (const WallMove &move : moves) {
        if (move.layer < 2)
            continue; // The first layer has a speed of its own.
        CAPTURE(move.layer, move.a.x(), move.a.y(), move.b.x(), move.b.y());
        const bool in_paint = on_front(move) && 0.5 * (move.a.x() + move.b.x()) > 0.;
        if (on_front(move)) {
            // No move runs across the border.
            CHECK_FALSE((std::min(move.a.x(), move.b.x()) < -0.05 && std::max(move.a.x(), move.b.x()) > 0.05));
            border_points += std::abs(move.b.x()) < 0.05;
        }
        if (move.length() > 1.)
            CHECK_THAT(move.speed, WithinAbs(in_paint ? share * wall_speed : wall_speed, 1.));
        painted += in_paint;
    }
    CHECK(painted >= 18);      // Inner and outer wall of nine layers.
    CHECK(border_points >= 18);
    // The line is neither interrupted nor thicker at the border.
    CHECK_THAT(sum_of(moves, [](const WallMove &m) { return m.e; }), WithinRel(sum_of(plain, [](const WallMove &m) { return m.e; }), 1e-3));
    CHECK_THAT(sum_of(moves, [](const WallMove &m) { return m.length(); }), WithinRel(sum_of(plain, [](const WallMove &m) { return m.length(); }), 1e-4));
}

TEST_CASE("The first layer of a painted wall is slowed down but not sped up", "[WallZones]")
{
    const auto [percent, expected] = GENERATE(table<int, double>({{50, 0.5}, {200, 1.}}));
    CAPTURE(percent);
    const DynamicPrintConfig config = zone_config({{"wall_zone_red_speed", percent}, {"initial_layer_speed", "30"}});
    const std::vector<WallMove> moves = wall_moves(painted_gcode(divided_box(), front_right(EnforcerBlockerType::WALL_ZONE_RED), config), config);
    size_t checked = 0;
    for (const WallMove &move : moves)
        if (move.layer == 1 && on_front(move) && std::max(move.a.x(), move.b.x()) > 1.) {
            CHECK_THAT(move.speed, WithinAbs(30. * expected, 1.));
            ++checked;
        }
    CHECK(checked > 0);
}

TEST_CASE("Painted walls keep the height shift and its extrusion", "[WallZones]")
{
    const DynamicPrintConfig config = zone_config({{"height_shift_overlap", "50%"}, {"wall_zone_green_speed", "50"}});
    const std::vector<WallMove> moves = wall_moves(painted_gcode(divided_box(), front_right(EnforcerBlockerType::WALL_ZONE_GREEN), config), config);
    const std::vector<WallMove> plain = wall_moves(painted_gcode(divided_box(), unpainted, config), config);
    REQUIRE_FALSE(moves.empty());
    size_t slowed = 0;
    for (const WallMove &move : moves)
        if (move.layer > 1 && on_front(move) && move.length() > 1. && move.a.x() + move.b.x() > 0.) {
            CHECK_THAT(move.speed, WithinAbs(0.5 * wall_speed, 1.));
            ++slowed;
        }
    CHECK(slowed > 0);
    auto volume_height = [](const WallMove &m) { return m.length() * m.z; };
    CHECK_THAT(sum_of(moves, volume_height), WithinRel(sum_of(plain, volume_height), 1e-3));
    CHECK_THAT(sum_of(moves, [](const WallMove &m) { return m.e; }), WithinRel(sum_of(plain, [](const WallMove &m) { return m.e; }), 1e-3));
}

TEST_CASE("Painted walls change their speed in a spiral vase", "[WallZones]")
{
    const DynamicPrintConfig config = zone_config({{"spiral_mode", "1"}, {"wall_loops", "1"}, {"top_shell_layers", "0"}, {"sparse_infill_density", "0%"},
                                                   {"bottom_shell_layers", "1"}, {"wall_zone_blue_speed", "50"}});
    const std::vector<WallMove> moves = wall_moves(painted_gcode(divided_box(), front_right(EnforcerBlockerType::WALL_ZONE_BLUE), config), config);
    size_t slow = 0, fast = 0;
    for (const WallMove &move : moves)
        if (move.layer > 3 && on_front(move) && move.length() > 1.) {
            const bool in_paint = move.a.x() + move.b.x() > 0.;
            CHECK_THAT(move.speed, WithinAbs(in_paint ? 0.5 * wall_speed : wall_speed, 1.));
            ++(in_paint ? slow : fast);
        }
    CHECK(slow > 0);
    CHECK(fast > 0);
}

namespace {

// The extents in mm of the contour and of the hole of each layer of a sliced cube with a hole.
std::vector<std::pair<Vec2d, Vec2d>> contour_and_hole_sizes(const Painter &paint, const DynamicPrintConfig &config)
{
    Print print;
    Model model;
    slice_painted(print, model, mesh(TestMesh::cube_with_hole), paint, config);
    print.process();
    std::vector<std::pair<Vec2d, Vec2d>> sizes;
    for (const Layer *layer : print.objects().front()->layers()) {
        REQUIRE(layer->lslices.size() == 1);
        REQUIRE(layer->lslices.front().holes.size() == 1);
        sizes.emplace_back(unscaled(layer->lslices.front().contour.bounding_box().size()), unscaled(layer->lslices.front().holes.front().bounding_box().size()));
    }
    return sizes;
}

// The walls of the hole face the middle of the part.
EnforcerBlockerType hole_red(const Vec3f &center, const Vec3f &normal)
{
    return std::abs(normal.z()) < 0.1f && center.head<2>().dot(normal.head<2>()) < 0.f ? EnforcerBlockerType::WALL_ZONE_RED : EnforcerBlockerType::NONE;
}

} // namespace

TEST_CASE("A painted hole gets smaller by a positive X-Y compensation and bigger by a negative one", "[WallZones]")
{
    const double shift = GENERATE(0.1, -0.1, 1., -1.);
    CAPTURE(shift);
    const auto base  = contour_and_hole_sizes(hole_red, zone_config());
    const auto moved = contour_and_hole_sizes(hole_red, zone_config({{"wall_zone_red_xy_compensation", shift}}));
    REQUIRE(base.size() == moved.size());
    REQUIRE_FALSE(base.empty());
    for (size_t i = 0; i < base.size(); ++i) {
        CAPTURE(i);
        for (int axis : {0, 1}) {
            // Both walls of the hole move, on the first layer too. The unpainted contour stays.
            CHECK_THAT(moved[i].second[axis] - base[i].second[axis], WithinAbs(-2. * shift, 0.005));
            CHECK_THAT(moved[i].first[axis] - base[i].first[axis], WithinAbs(0., 0.001));
        }
    }
}

TEST_CASE("Only the painted half of a wall moves, with a ramp of ten times the shift inside the paint", "[WallZones]")
{
    const double shift = GENERATE(0.1, 1., -0.5);
    CAPTURE(shift);
    const DynamicPrintConfig config = zone_config({{"wall_zone_green_xy_compensation", shift}});
    Print print;
    Model model;
    slice_painted(print, model, divided_box(), front_right(EnforcerBlockerType::WALL_ZONE_GREEN), config);
    print.process();
    for (const Layer *layer : print.objects().front()->layers()) {
        REQUIRE(layer->lslices.size() == 1);
        const Polygon &contour = layer->lslices.front().contour;
        auto front_y = [&contour](double x) {
            double y = 1e3;
            for (const Line &line : contour.lines()) {
                const Vec2d a = unscaled(line.a), b = unscaled(line.b);
                if (std::min(a.x(), b.x()) <= x && std::max(a.x(), b.x()) >= x && a.x() != b.x())
                    y = std::min(y, a.y() + (b.y() - a.y()) * (x - a.x()) / (b.x() - a.x()));
            }
            return y;
        };
        const double ramp = 10. * std::abs(shift);
        // The object is centered, so the border of the paint lies at x = 0. Plus moves the front to smaller y.
        CHECK_THAT(front_y(-20.), WithinAbs(-10., 0.002));
        CHECK_THAT(front_y(-0.1), WithinAbs(-10., 0.008));
        CHECK_THAT(front_y(0.5 * ramp), WithinAbs(-10. - 0.5 * shift, 0.015));
        CHECK_THAT(front_y(ramp + 0.2), WithinAbs(-10. - shift, 0.008));
        // The full shift right up to the corner.
        CHECK_THAT(front_y(29.9), WithinAbs(-10. - shift, 0.003));
    }
}

TEST_CASE("Painted walls keep their speed when they move", "[WallZones]")
{
    const double shift = GENERATE(0.15, -0.15);
    const char *with_speed = GENERATE("50", "100");
    CAPTURE(shift, with_speed);
    auto speeds = [with_speed](double shift) {
        const DynamicPrintConfig config = zone_config({{"enable_overhang_speed", "1"}, {"overhang_1_4_speed", "20"}, {"overhang_2_4_speed", "20"},
                                                       {"overhang_inward_25_speed", "20"}, {"overhang_inward_100_speed", "20"},
                                                       {"wall_zone_blue_speed", with_speed}, {"wall_zone_blue_xy_compensation", shift}});
        std::vector<double> out;
        for (const WallMove &move : wall_moves(painted_gcode(divided_box(), front_right(EnforcerBlockerType::WALL_ZONE_BLUE), config), config))
            if (move.layer > 1 && move.length() > 5.)
                out.emplace_back(move.speed);
        std::sort(out.begin(), out.end());
        return out;
    };
    const std::vector<double> base = speeds(0.), moved = speeds(shift);
    REQUIRE_FALSE(base.empty());
    REQUIRE_FALSE(moved.empty());
    CHECK_THAT(moved.front(), WithinAbs(base.front(), 1.));
    CHECK_THAT(moved.back(), WithinAbs(base.back(), 1.));
}

namespace {

constexpr EnforcerBlockerType Unpainted = EnforcerBlockerType::NONE;
constexpr EnforcerBlockerType Green     = EnforcerBlockerType::WALL_ZONE_GREEN;
constexpr EnforcerBlockerType Red       = EnforcerBlockerType::WALL_ZONE_RED;

// The front and the back of a wall along x.
Painter faces(EnforcerBlockerType front, EnforcerBlockerType back)
{
    return [front, back](const Vec3f &, const Vec3f &normal) { return normal.y() < -0.9f ? front : normal.y() > 0.9f ? back : EnforcerBlockerType::NONE; };
}

// A wall 40 mm long along x.
TriangleMesh straight_wall(double thickness) { return TriangleMesh(its_make_cube(40., thickness, box_height)); }

struct WallKind
{
    const char *generator, *overlap, *loops;
    double      thickness;
    size_t      lines; // across the wall
};

DynamicPrintConfig thin_config(const WallKind &wall, std::initializer_list<ConfigBase::SetDeserializeItem> items = {})
{
    DynamicPrintConfig config = zone_config({{"wall_generator", wall.generator}, {"outer_wall_overlap", wall.overlap}, {"wall_loops", wall.loops},
                                             {"outer_wall_line_width", "0.4"}, {"inner_wall_line_width", "0.4"}, {"detect_thin_wall", "1"}});
    config.set_deserialize_strict(items);
    return config;
}

// The moves along a wall that runs along x, without the first layer, which has a speed of its own.
std::vector<WallMove> along_wall(const std::vector<WallMove> &moves)
{
    std::vector<WallMove> out;
    for (const WallMove &move : moves)
        if (move.layer > 1 && move.length() > 1. && std::abs(move.b.x() - move.a.x()) > 0.9 * move.length())
            out.push_back(move);
    return out;
}

} // namespace

TEST_CASE("A line between two painted faces prints at the lower speed", "[WallZones][BothFaces]")
{
    const WallKind wall = GENERATE(WallKind{"classic", "10%", "1", 0.4, 1}, WallKind{"classic", "10%", "2", 0.25, 1}, WallKind{"classic", "90%", "1", 0.38, 1},
                                   WallKind{"classic", "90%", "1", 0.5, 2}, WallKind{"arachne", "10%", "2", 0.4, 1}, WallKind{"arachne", "10%", "2", 0.6, 1});
    struct Paint { EnforcerBlockerType front, back; double share; };
    const Paint paint = GENERATE(Paint{Green, Red, 0.5}, Paint{Red, Green, 0.5}, Paint{Unpainted, Red, 2.}, Paint{Red, Unpainted, 2.},
                                 Paint{Unpainted, Green, 0.5}, Paint{Unpainted, Unpainted, 1.}, Paint{Red, Red, 2.});
    const char *overhang_speed = GENERATE("0", "1");
    CAPTURE(wall.generator, wall.overlap, wall.thickness, int(paint.front), int(paint.back), overhang_speed);
    const DynamicPrintConfig    config = thin_config(wall, {{"enable_overhang_speed", overhang_speed}, {"wall_zone_green_speed", "50"}, {"wall_zone_red_speed", "200"}});
    const std::vector<WallMove> moves  = along_wall(wall_moves(painted_gcode(straight_wall(wall.thickness), faces(paint.front, paint.back), config), config));
    double length = 0.;
    for (const WallMove &move : moves) {
        CAPTURE(move.layer, move.a.x(), move.a.y(), move.b.x());
        CHECK_THAT(move.speed, WithinAbs(paint.share * wall_speed, 1.));
        length += move.length();
    }
    CHECK_THAT(length, WithinAbs(9. * 40. * wall.lines, 9. * wall.lines));
}

TEST_CASE("The lines of a thick wall keep the speed of their own face, the one in the middle takes the lower speed", "[WallZones][BothFaces]")
{
    const double                thickness = GENERATE(0.8, 1.2, 3.);
    const WallKind              wall{"classic", "0%", "2", thickness, 0};
    const DynamicPrintConfig    config = thin_config(wall, {{"wall_zone_green_speed", "50"}, {"wall_zone_red_speed", "200"}});
    const std::vector<WallMove> moves  = along_wall(wall_moves(painted_gcode(straight_wall(thickness), faces(Green, Red), config), config));
    CAPTURE(thickness);
    size_t front = 0, middle = 0, back = 0;
    for (const WallMove &move : moves) {
        CAPTURE(move.layer, move.a.y());
        ++(std::abs(move.a.y()) < 0.02 ? middle : move.a.y() < 0. ? front : back);
        CHECK_THAT(move.speed, WithinAbs((move.a.y() < 0.02 ? 0.5 : 2.) * wall_speed, 1.));
    }
    CHECK(front >= 9);
    CHECK(back >= 9);
    CHECK((middle > 0) == (thickness == 1.2));
}

TEST_CASE("A line between two faces changes its speed where the paint of one of them does", "[WallZones][BothFaces]")
{
    // The front is unpainted up to x = 0 and red from there on, the back is green.
    TriangleMesh mesh = divided_box();
    mesh.scale(Vec3f(1.f, 0.02f, 1.f));
    auto paint = [](const Vec3f &center, const Vec3f &normal) { return normal.y() > 0.9f ? Green : front_right(Red)(center, normal); };
    const DynamicPrintConfig    config = thin_config({"classic", "10%", "1"}, {{"wall_zone_green_speed", "200"}, {"wall_zone_red_speed", "50"}});
    const std::vector<WallMove> moves  = along_wall(wall_moves(painted_gcode(std::move(mesh), paint, config), config));
    REQUIRE(moves.size() == 18);
    for (const WallMove &move : moves) {
        CAPTURE(move.layer, move.a.x(), move.b.x());
        CHECK(std::min(std::abs(move.a.x()), std::abs(move.b.x())) < 0.05);
        CHECK_THAT(move.speed, WithinAbs((move.a.x() + move.b.x() < 0. ? 2. : 0.5) * wall_speed, 1.));
    }
}

TEST_CASE("A thin wall keeps the lower speed around its corner", "[WallZones][BothFaces]")
{
    const WallKind wall = GENERATE(WallKind{"classic", "10%", "1", 0.4}, WallKind{"classic", "90%", "1", 0.5}, WallKind{"arachne", "10%", "2", 0.5});
    CAPTURE(wall.generator, wall.thickness);
    const float t = float(wall.thickness), h = float(box_height);
    const std::vector<Vec2f>  corners{{0.f, 0.f}, {20.f, 0.f}, {20.f, t}, {t, t}, {t, 20.f}, {0.f, 20.f}};
    std::vector<Vec3f>        vertices;
    std::vector<Vec3i32>      triangles;
    for (float z : {0.f, h})
        for (const Vec2f &corner : corners)
            vertices.emplace_back(corner.x(), corner.y(), z);
    for (int i = 0; i < 6; ++i) {
        const int next = (i + 1) % 6;
        triangles.emplace_back(i, next, next + 6);
        triangles.emplace_back(i, next + 6, i + 6);
        if (i > 0 && i < 5) {
            triangles.emplace_back(0, i + 1, i);
            triangles.emplace_back(6, i + 6, i + 7);
        }
    }
    // The outside is red, the inside and the two ends are green.
    auto paint = [](const Vec3f &, const Vec3f &normal) { return std::abs(normal.z()) > 0.5f ? Unpainted : normal.x() + normal.y() < 0.f ? Red : Green; };
    const DynamicPrintConfig    config = thin_config(wall, {{"wall_zone_green_speed", "50"}, {"wall_zone_red_speed", "200"}});
    const std::vector<WallMove> moves  = wall_moves(painted_gcode(TriangleMesh(vertices, triangles), paint, config), config);
    double length = 0.;
    for (const WallMove &move : moves)
        if (move.layer > 1) {
            CAPTURE(move.layer, move.a.x(), move.a.y(), move.b.x(), move.b.y());
            CHECK_THAT(move.speed, WithinAbs(0.5 * wall_speed, 1.));
            length += move.length();
        }
    CHECK(length > 9. * 38.);
}

namespace {

// Where the front and the back of a wall along x lie, in the middle of its length and on every layer.
std::pair<double, double> wall_faces(const Print &print)
{
    std::pair<double, double> faces{0., 0.};
    for (const Layer *layer : print.objects().front()->layers()) {
        REQUIRE(layer->lslices.size() == 1);
        const BoundingBox box = intersection(Polygons{layer->lslices.front().contour}, Polygons{BoundingBox(Point::new_scale(-5., -50.), Point::new_scale(5., 50.)).polygon()})
                                    .front().bounding_box();
        const std::pair<double, double> now{unscaled(box.min.y()), unscaled(box.max.y())};
        if (layer->id() > 0) {
            CHECK_THAT(now.first, WithinAbs(faces.first, 0.001));
            CHECK_THAT(now.second, WithinAbs(faces.second, 0.001));
        }
        faces = now;
    }
    return faces;
}

} // namespace

TEST_CASE("Both faces of a thin wall move by the smaller compensation", "[WallZones][BothFaces]")
{
    struct Case { EnforcerBlockerType front, back; double green, red, front_shift, back_shift; };
    const Case c = GENERATE(Case{Green, Red, 0.1, 0.5, 0.1, 0.1}, Case{Red, Green, 0.1, 0.5, 0.1, 0.1}, Case{Green, Red, -0.05, 0.5, -0.05, -0.05},
                            Case{Green, Red, 0.3, -0.05, -0.05, -0.05}, Case{Green, Red, 0.05, -0.05, -0.05, -0.05}, Case{Green, Red, 0., 0.3, 0., 0.},
                            // An unpainted face stays and does not hold back the other one.
                            Case{Unpainted, Red, 0.1, 0.5, 0., 0.5}, Case{Red, Unpainted, 0.1, 0.5, 0.5, 0.}, Case{Unpainted, Unpainted, 0.1, 0.5, 0., 0.});
    const WallKind wall = GENERATE(WallKind{"classic", "10%", "1", 0.3}, WallKind{"classic", "90%", "1", 0.35}, WallKind{"arachne", "10%", "2", 0.4});
    CAPTURE(wall.generator, wall.overlap, int(c.front), int(c.back), c.green, c.red);
    Print print;
    Model model;
    slice_painted(print, model, straight_wall(wall.thickness), faces(c.front, c.back),
                  thin_config(wall, {{"wall_zone_green_xy_compensation", c.green}, {"wall_zone_red_xy_compensation", c.red}}));
    print.process();
    const auto [front, back] = wall_faces(print);
    CHECK_THAT(front, WithinAbs(-0.5 * wall.thickness - c.front_shift, 0.004));
    CHECK_THAT(back, WithinAbs(0.5 * wall.thickness + c.back_shift, 0.004));
}

TEST_CASE("Each face of a thick wall moves by its own compensation", "[WallZones][BothFaces]")
{
    const double thickness = GENERATE(0.8, 5.);
    CAPTURE(thickness);
    Print print;
    Model model;
    slice_painted(print, model, straight_wall(thickness), faces(Green, Red),
                  thin_config({"classic", "10%", "1"}, {{"wall_zone_green_xy_compensation", "0.1"}, {"wall_zone_red_xy_compensation", "0.5"}}));
    print.process();
    const auto [front, back] = wall_faces(print);
    CHECK_THAT(front, WithinAbs(-0.5 * thickness - 0.1, 0.004));
    CHECK_THAT(back, WithinAbs(0.5 * thickness + 0.5, 0.004));
}

TEST_CASE("Between two painted faces the speed is the lower one after they moved", "[WallZones][BothFaces]")
{
    const auto [front, back, share] = GENERATE(table<EnforcerBlockerType, EnforcerBlockerType, double>({{Green, Red, 0.5}, {Unpainted, Red, 2.}, {Red, Unpainted, 2.}}));
    const double shift = GENERATE(0.1, -0.1);
    CAPTURE(int(front), int(back), shift);
    const DynamicPrintConfig config = thin_config({"arachne", "10%", "2"}, {{"wall_zone_green_speed", "50"}, {"wall_zone_red_speed", "200"},
                                                                         {"wall_zone_green_xy_compensation", shift}, {"wall_zone_red_xy_compensation", shift}});
    const std::vector<WallMove> moves = along_wall(wall_moves(painted_gcode(straight_wall(0.4), faces(front, back), config), config));
    REQUIRE_FALSE(moves.empty());
    for (const WallMove &move : moves)
        CHECK_THAT(move.speed, WithinAbs(share * wall_speed, 1.));
}

TEST_CASE("The compensation of a painted wall follows a changed line width", "[WallZones][BothFaces]")
{
    // 0.6 mm hold two lines of 0.4 mm, but only one of 0.8 mm.
    DynamicPrintConfig config = thin_config({"classic", "10%", "1"}, {{"wall_zone_green_xy_compensation", "0.1"}, {"wall_zone_red_xy_compensation", "0.5"}});
    Print print;
    Model model;
    slice_painted(print, model, straight_wall(0.6), faces(Green, Red), config);
    print.process();
    CHECK_THAT(wall_faces(print).second, WithinAbs(0.3 + 0.5, 0.004));
    config.set_deserialize_strict({{"outer_wall_line_width", "0.8"}, {"initial_layer_line_width", "0.8"}});
    print.apply(model, config);
    print.process();
    CHECK_THAT(wall_faces(print).second, WithinAbs(0.3 + 0.1, 0.004));
}

TEST_CASE("The circle paints a wall from inside only when it is asked to", "[WallZones][FromInside]")
{
    // Looking along y, from the front. The far wall at y = 10 turns its back to the camera.
    const TriangleMesh mesh = make_cube(10., 10., 10.);
    const auto normals = its_face_normals(mesh.its);
    std::vector<int> far_wall;
    for (int i = 0; i < int(normals.size()); ++i)
        if (normals[i].y() > 0.9f)
            far_wall.push_back(i);
    REQUIRE(far_wall.size() == 2);

    const bool from_inside = GENERATE(false, true);
    CAPTURE(from_inside);
    TriangleSelector selector(mesh);
    auto cursor = TriangleSelector::SinglePointCursor::cursor_factory(Vec3f(5.f, 10.f, 5.f), Vec3f(5.f, -100.f, 5.f), 20.f, TriangleSelector::CIRCLE,
                                                                      Transform3d::Identity(), TriangleSelector::ClippingPlane());
    cursor->set_from_inside(from_inside);
    selector.select_patch(far_wall.front(), std::move(cursor), Green, Transform3d::Identity(), true);
    const indexed_triangle_set painted = selector.get_facets(Green);
    REQUIRE_FALSE(painted.indices.empty());
    double area = 0.;
    for (const Vec3i32 &t : painted.indices)
        area += 0.5 * (painted.vertices[t[1]] - painted.vertices[t[0]]).cross(painted.vertices[t[2]] - painted.vertices[t[0]]).norm();
    // The whole far wall, or without from_inside only the triangle it starts on.
    CHECK_THAT(area, WithinAbs(from_inside ? 100. : 50., 0.01));
}

// A 60 x 20 x 2 mm box with a 20 mm wide hole that leaves a wall of 0.4 mm at the front, less than one 0.5 mm line.
TEST_CASE("The outer line at a narrow place beside a hole keeps the paint of the contour", "[WallZones][NarrowPlace]")
{
    const char *shift = GENERATE("0", "0.1", "-0.1");
    CAPTURE(shift);
    const float h = float(box_height);
    std::vector<Vec3f> points;
    for (const float z : {0.f, h}) {
        for (const Vec2f &p : {Vec2f(-30.f, -10.f), Vec2f(30.f, -10.f), Vec2f(30.f, 10.f), Vec2f(-30.f, 10.f)})
            points.emplace_back(p.x(), p.y(), z);
        for (const Vec2f &p : {Vec2f(-10.f, -9.6f), Vec2f(10.f, -9.6f), Vec2f(10.f, 2.f), Vec2f(-10.f, 2.f)})
            points.emplace_back(p.x(), p.y(), z);
    }
    std::vector<Vec3i32> faces;
    for (int k = 0; k < 4; ++ k) {
        const int l = (k + 1) % 4; // 0-3 contour, 4-7 hole, the same 8 higher at the top
        for (const Vec3i32 &face : {Vec3i32(k, l, 8 + l), Vec3i32(k, 8 + l, 8 + k), Vec3i32(4 + l, 4 + k, 12 + k), Vec3i32(4 + l, 12 + k, 12 + l),
                                    Vec3i32(8 + k, 8 + l, 12 + l), Vec3i32(8 + k, 12 + l, 12 + k), Vec3i32(l, k, 4 + k), Vec3i32(l, 4 + k, 4 + l)})
            faces.emplace_back(face);
    }
    const Painter front = [](const Vec3f &center, const Vec3f &normal) {
        return normal.y() < -0.9f && center.y() < -9.9f ? EnforcerBlockerType::WALL_ZONE_RED : EnforcerBlockerType::NONE; };
    const DynamicPrintConfig config = zone_config({{"wall_generator", "classic"}, {"wall_loops", "1"}, {"outer_wall_line_width", "0.5"},
        {"wall_zone_red_speed", 50.}, {"wall_zone_red_xy_compensation", shift}});
    std::vector<double> length(20, 0.);
    for (const WallMove &move : wall_moves(painted_gcode(TriangleMesh(points, faces), front, config), config))
        if (move.layer >= 2 && on_front(move) && move.a.y() < -9.) {
            length[move.layer] += move.length();
            if (move.length() > 1.)
                CHECK_THAT(move.speed, WithinAbs(0.5 * wall_speed, 1.));
        }
    // From one side of the box to the other, once.
    for (int layer = 2; layer <= 10; ++ layer) {
        CAPTURE(layer);
        CHECK_THAT(length[layer], WithinAbs(59.5, 0.6));
    }
}
