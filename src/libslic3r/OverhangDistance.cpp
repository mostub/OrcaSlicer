#include "OverhangDistance.hpp"

#include "BoundingBox.hpp"
#include "ClipperUtils.hpp"
#include "ExPolygon.hpp"
#include "Point.hpp"
#include "Polygon.hpp"
#include "libslic3r.h"

#include <cstddef>
#include <utility>

namespace Slic3r::OverhangDistance {

namespace {

// Clipper2 rounds the number of steps of an arc, so a step can be 1.5 times as long as asked for and deviate 2.25 times as
// much. With the points thin_out() removes that stays within max_deviation.
constexpr double arc_tolerance  = 0.0015;
constexpr double thin_tolerance = 0.0015;
static_assert(2.25 * arc_tolerance + thin_tolerance <= max_deviation);

// The least overlap with the layer below that holds an island, in mm2.
constexpr double min_contact_area = 1e-4;

// Every offset turns a corner of an arc into two, so their number would double with each layer. Removes corners that point
// away from the material and lie within the tolerance of the line past them: the polygon only gets smaller.
void thin_out(Polygon &polygon)
{
    const Points &points = polygon.points;
    if (points.size() < 4)
        return;
    const double tolerance = scale_(thin_tolerance);
    // Contours are counterclockwise and holes clockwise, so the material is left of the line in both.
    auto removable = [&points, tolerance](size_t from, size_t to) {
        const Vec2d  line   = (points[to % points.size()] - points[from]).cast<double>();
        const double length = line.norm();
        if (length == 0.)
            return false;
        for (size_t i = from + 1; i < to; ++i) {
            const Vec2d  to_point = (points[i] - points[from]).cast<double>();
            const double outside  = -cross2(line, to_point) / length;
            const double along    = line.dot(to_point) / length;
            if (outside < 0. || outside > tolerance || along < 0. || along > length)
                return false;
        }
        return true;
    };
    Points kept;
    kept.reserve(points.size());
    for (size_t from = 0; from < points.size();) {
        kept.emplace_back(points[from]);
        size_t to = from + 1;
        while (to < points.size() && removable(from, to + 1))
            ++to;
        from = to;
    }
    if (kept.size() >= 3)
        polygon.points = std::move(kept);
}

Polygons near(const ExPolygons &expolygons, const ExPolygon &island)
{
    return ClipperUtils::clip_clipper_polygons_with_subject_bbox(expolygons, get_extents(island).inflated(SCALED_EPSILON));
}

// Whether more than the rounding of the coordinates lies outside.
bool sticks_out(const ExPolygon &island, const Polygons &allowed)
{
    const ExPolygons beyond = diff_ex(ExPolygons{island}, allowed);
    return !beyond.empty() && !offset_ex(beyond, -ClipperSafetyOffset).empty();
}

bool lies_on(const ExPolygon &island, const ExPolygons &below)
{
    return area(intersection_ex(ExPolygons{island}, near(below, island))) >= min_contact_area / (SCALING_FACTOR * SCALING_FACTOR);
}

} // namespace

ExPolygons grow(const ExPolygons &below, double distance)
{
    if (distance <= 0.)
        return below;
    ExPolygons grown = offset_ex(below, scaled<float>(distance), jtRound, scale_(arc_tolerance));
    for (ExPolygon &expolygon : grown) {
        thin_out(expolygon.contour);
        for (Polygon &hole : expolygon.holes)
            thin_out(hole);
    }
    return grown;
}

ExPolygons limit(const ExPolygons &outline, const ExPolygons &below, double distance)
{
    if (outline.empty() || below.empty())
        return {};
    if (outline == below || diff_ex(outline, below).empty())
        return outline;

    const ExPolygons allowed = grow(below, distance);
    ExPolygons       limited;
    limited.reserve(outline.size());
    for (const ExPolygon &island : outline) {
        const Polygons allowed_near = near(allowed, island);
        if (!sticks_out(island, allowed_near)) {
            if (lies_on(island, below))
                limited.emplace_back(island);
            continue;
        }
        for (ExPolygon &piece : intersection_ex(ExPolygons{island}, allowed_near))
            if (lies_on(piece, below) && !offset_ex(piece, -scaled<float>(0.5 * min_island_width)).empty())
                limited.emplace_back(std::move(piece));
    }
    return limited;
}

ExPolygons clip(const ExPolygons &slices, const ExPolygons &limited_outline)
{
    ExPolygons clipped;
    clipped.reserve(slices.size());
    for (const ExPolygon &slice : slices) {
        const Polygons allowed = near(limited_outline, slice);
        if (sticks_out(slice, allowed))
            append(clipped, intersection_ex(ExPolygons{slice}, allowed));
        else
            clipped.emplace_back(slice);
    }
    return clipped;
}

} // namespace Slic3r::OverhangDistance
