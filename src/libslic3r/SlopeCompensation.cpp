#include "SlopeCompensation.hpp"

#include "ClipperUtils.hpp"
#include "Line.hpp"
#include "Point.hpp"
#include "Polygon.hpp"
#include "PrintConfig.hpp"
#include "WallLean.hpp"
#include "libslic3r.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <functional>
#include <optional>
#include <utility>
#include <vector>

namespace Slic3r {

SlopeCompensation::SlopeCompensation(const PrintObjectConfig &config)
{
    auto limited = [](const ConfigOptionFloat &value) { return std::clamp(value.value, -limit, limit); };
    outward = {limited(config.xy_slope_compensation_25), limited(config.xy_slope_compensation_100),
               limited(config.xy_slope_compensation_175), limited(config.xy_slope_compensation_250)};
    inward  = {limited(config.xy_slope_compensation_inward_25), limited(config.xy_slope_compensation_inward_100)};
}

bool SlopeCompensation::enabled() const
{
    auto is_set = [](double value) { return value != 0.; };
    return std::any_of(outward.begin(), outward.end(), is_set) || std::any_of(inward.begin(), inward.end(), is_set);
}

double SlopeCompensation::max_growth() const
{
    return std::max({0., *std::max_element(outward.begin(), outward.end()), *std::max_element(inward.begin(), inward.end())});
}

double SlopeCompensation::at(double lean) const
{
    if (lean >= 0.)
        return WallLean::inward_value(float(lean), 0.f, float(inward[0]), float(inward[1]));
    const std::array<double, 5> leans{double(WallLean::vertical_tolerance), 0.25, 1., 1.75, 2.5};
    const std::array<double, 5> values{0., outward[0], outward[1], outward[2], outward[3]};
    const double overhang = -lean;
    if (overhang <= leans.front())
        return 0.;
    for (size_t i = 1; i < leans.size(); ++i)
        if (overhang <= leans[i])
            return values[i - 1] + (values[i] - values[i - 1]) * (overhang - leans[i - 1]) / (leans[i] - leans[i - 1]);
    return values.back();
}

namespace {

// The lean is measured about this often along a wall.
constexpr double sample_spacing = 0.5; // mm
// With painted wall zones, whose borders and ramps lie anywhere along it.
constexpr double zone_sample_spacing = 0.1; // mm
// Edges that turn by less are facets of one curved wall, which moves as a whole.
const double facet_cos = std::cos(30. * PI / 180.);

// How far straight out from a wall, or into it, the same wall is looked for in the outline below, in layer heights. No
// value changes that far out.
constexpr double reach = 3.;

// An edge of a polygon and how far each of its pieces, all of the same length, moves along `outward`.
struct MovedEdge
{
    Vec2d               a, b;
    Vec2d               outward;
    std::vector<double> moves;
};

// A piece of a wall while its lean is looked for.
struct WallPiece
{
    double                length;
    bool                  over_material; // The layer below has material here.
    std::optional<double> lean;          // Inward, a share of the layer height. Empty where the wall is not found below.
};

// Measures straight across the wall, not to the nearest edge below: next to a corner that belongs to the other wall.
WallPiece measure_piece(const WallLean::Outline &below, const Vec2d &face, const Vec2d &outward, double length, double layer_height)
{
    const Vec3d  from(face.x(), face.y(), 0.);
    const double inside = -below.distance_from_lines<true>(from);
    WallPiece    piece{length, inside > 0., {}};
    if (std::abs(inside) < 0.001) {
        piece.lean = 0.;
        return piece;
    }
    const double side = piece.over_material ? 1. : -1.;
    const Vec3d  out(outward.x(), outward.y(), 0.);
    double       nearest = reach * layer_height;
    for (const auto &[hit, line_idx] : below.intersections_with_line<false>(Linef3(from, from + side * nearest * out))) {
        const Linef3 &line   = below.get_line(line_idx);
        const Vec3d   along  = line.b - line.a;
        const double  offset = (hit - from).norm();
        // Material lies to the left of the lines, so this is a wall that faces the same way.
        if (along.y() * outward.x() - along.x() * outward.y() > 0. && offset <= nearest) {
            nearest    = offset;
            piece.lean = side * offset / layer_height;
        }
    }
    return piece;
}

// Fills in the lean where the wall, which runs from corner to corner, was not found below. A sloped neighbour cuts the end
// of a wall off below, or lengthens it: a piece there leans as the wall next to it. Anywhere else the wall is a ledge.
void fill_leans(std::vector<WallPiece> &wall, double layer_height)
{
    for (size_t begin = 0; begin < wall.size();) {
        if (wall[begin].lean) {
            ++begin;
            continue;
        }
        size_t end    = begin;
        double length = 0.;
        for (; end < wall.size() && !wall[end].lean; ++end)
            length += wall[end].length;
        const bool at_start = begin == 0, at_end = end == wall.size();
        const bool cut_off  = at_start != at_end && length <= reach * layer_height + sample_spacing;
        const std::optional<double> neighbor = cut_off ? wall[at_start ? end : begin - 1].lean : std::nullopt;
        for (size_t i = begin; i < end; ++i)
            wall[i].lean = neighbor.value_or(wall[i].over_material ? reach : -reach);
        begin = end;
    }
}

// Adds the corner between two moved edges at `corner`. Each wall stays in its own moved plane, so a vertical wall next to
// a sloped one is lengthened or shortened, not turned.
void add_corner(std::vector<Vec2d> &out, const Vec2d &corner, const MovedEdge &before, const MovedEdge &after)
{
    const double d1 = before.moves.back(), d2 = after.moves.front();
    const Vec2d &n1 = before.outward, &n2 = after.outward;
    const double dot = n1.dot(n2);
    if (dot > facet_cos) {
        out.emplace_back(corner + (n1 + n2) * (0.5 * (d1 + d2) / (1. + dot)));
        return;
    }
    const double sin2 = 1. - dot * dot;
    if (sin2 > EPSILON) {
        const Vec2d move = n1 * ((d1 - d2 * dot) / sin2) + n2 * ((d2 - d1 * dot) / sin2);
        if (move.norm() <= 2. * std::max(std::abs(d1), std::abs(d2))) {
            out.emplace_back(corner + move);
            return;
        }
    }
    // Too sharp to extend both walls to their intersection.
    out.emplace_back(corner + n1 * d1);
    out.emplace_back(corner + n2 * d2);
}

// Moves the walls of `polygon`, a contour or a hole of an ExPolygon, so its material lies to the left. Returns whether any moves.
// `below` is nullptr to leave the lean out, `zones` to leave the paint out.
bool move_walls(Polygon &polygon, const WallLean::Outline *below, double layer_height, const SlopeCompensation &compensation,
                const WallZoneMap *zones, const WallZoneValues &shifts, double shared_width)
{
    const double           spacing = zones == nullptr ? sample_spacing : zone_sample_spacing;
    std::vector<MovedEdge> edges;
    bool                   moved  = false;
    const Points          &points = polygon.points;
    for (size_t i = 0; i < points.size(); ++i) {
        const Vec2d  a = unscaled(points[i]), b = unscaled(points[i + 1 == points.size() ? 0 : i + 1]);
        const double length = (b - a).norm();
        if (length < EPSILON)
            continue;
        const Vec2d along = (b - a) / length;
        edges.push_back({a, b, Vec2d(along.y(), -along.x()), std::vector<double>(std::max(1, int(std::ceil(length / spacing))))});
    }
    if (edges.size() < 3)
        return false;

    // Start at a corner, so no wall is split.
    bool closed = true;
    for (size_t i = 0; i < edges.size(); ++i)
        if (edges[i == 0 ? edges.size() - 1 : i - 1].outward.dot(edges[i].outward) <= facet_cos) {
            std::rotate(edges.begin(), edges.begin() + i, edges.end());
            closed = false;
            break;
        }
    std::vector<WallPiece>     wall;
    std::vector<WallZonePiece> painted;
    for (size_t first = 0, last = 0; first < edges.size(); first = last) {
        wall.clear();
        painted.clear();
        do {
            const MovedEdge &edge   = edges[last];
            const size_t     pieces = edge.moves.size();
            const double     length = (edge.b - edge.a).norm() / pieces;
            for (size_t k = 0; k < pieces; ++k) {
                const Vec2d face = edge.a + (edge.b - edge.a) * ((k + 0.5) / pieces);
                if (below != nullptr)
                    wall.emplace_back(measure_piece(*below, face, edge.outward, length, layer_height));
                if (zones != nullptr)
                    painted.push_back({zones->shift_zone_at(face, edge.outward, shared_width, shifts), length});
            }
            ++last;
        } while (last < edges.size() && edges[last - 1].outward.dot(edges[last].outward) > facet_cos);
        fill_leans(wall, layer_height);
        ramp_wall_zone_shifts(painted, closed, shifts);
        size_t piece = 0;
        for (size_t i = first; i < last; ++i)
            for (double &move : edges[i].moves) {
                move = (below == nullptr ? 0. : compensation.at(*wall[piece].lean)) + (zones == nullptr ? 0. : painted[piece].shift);
                moved |= move != 0.;
                ++piece;
            }
    }
    if (!moved)
        return false;

    std::vector<Vec2d> out;
    for (size_t i = 0; i < edges.size(); ++i) {
        const MovedEdge &edge = edges[i];
        add_corner(out, edge.a, edges[i == 0 ? edges.size() - 1 : i - 1], edge);
        const size_t pieces = edge.moves.size();
        if (std::adjacent_find(edge.moves.begin(), edge.moves.end(), std::not_equal_to<double>()) != edge.moves.end())
            for (size_t k = 0; k < pieces; ++k)
                out.emplace_back(edge.a + (edge.b - edge.a) * ((k + 0.5) / pieces) + edge.outward * edge.moves[k]);
    }
    polygon.points.clear();
    polygon.points.reserve(out.size());
    for (const Vec2d &point : out)
        polygon.points.emplace_back(scaled<coord_t>(point.x()), scaled<coord_t>(point.y()));
    return true;
}

} // namespace

ExPolygons compensate_slopes(const ExPolygons &outline, const WallLean::Outline &below, double layer_height, const SlopeCompensation &compensation,
                             const WallZoneMap *zones, const WallZoneValues &shifts, double shared_width)
{
    const WallLean::Outline *leaned_over = compensation.enabled() && layer_height > 0. && !below.get_lines().empty() ? &below : nullptr;
    if (std::all_of(shifts.begin(), shifts.end(), [](double shift) { return shift == 0.; }))
        zones = nullptr;
    if (leaned_over == nullptr && zones == nullptr)
        return outline;
    ExPolygons out;
    out.reserve(outline.size());
    bool moved = false;
    for (const ExPolygon &island : outline) {
        Polygon  contour       = island.contour;
        Polygons holes         = island.holes;
        bool     island_moved  = move_walls(contour, leaned_over, layer_height, compensation, zones, shifts, shared_width);
        for (Polygon &hole : holes)
            island_moved |= move_walls(hole, leaned_over, layer_height, compensation, zones, shifts, shared_width);
        if (!island_moved) {
            out.emplace_back(island);
            continue;
        }
        moved = true;
        // Walls that crossed each other left loops that run the other way round, which the positive rule drops.
        for (Polygon &hole : holes)
            hole.reverse();
        Polygons gaps;
        for (const Polygon &hole : holes)
            append(gaps, union_({hole}, pftPositive));
        append(out, diff_ex(union_({contour}, pftPositive), gaps));
    }
    if (!moved)
        return outline;
    // Islands can have grown into each other. The points added along straight walls are not needed.
    return expolygons_simplify(union_ex(out), scaled<double>(0.0025));
}

} // namespace Slic3r
