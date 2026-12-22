#include <catch2/catch_message.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <catch2/matchers/catch_matchers.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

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
