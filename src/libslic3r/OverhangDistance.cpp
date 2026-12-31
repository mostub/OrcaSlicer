#include "OverhangDistance.hpp"

#include "BoundingBox.hpp"
#include "ClipperUtils.hpp"
#include "ExPolygon.hpp"
#include "Point.hpp"
#include "Polygon.hpp"
#include "libslic3r.h"

#include <algorithm>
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

Polygons near(const ExPolygons &expolygons, const BoundingBox &box)
{
    return ClipperUtils::clip_clipper_polygons_with_subject_bbox(expolygons, box.inflated(SCALED_EPSILON));
}

Polygons near(const ExPolygons &expolygons, const ExPolygon &island) { return near(expolygons, get_extents(island)); }

Polygon circle(const Point &center, double radius)
{
    Polygon out = make_circle(radius, scaled<double>(max_deviation));
    out.translate(center);
    return out;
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

// Two arms of the layer below that grow towards each other meet at one point of their round ends first. The connection is
// narrower than a line there and has a notch beside it, which the walls would follow. Takes the connections out of
// `pieces`, what the cut left of `island`, until the notch is nearly filled. Only removes material, and none that lies on
// the layer below.
ExPolygons keep_arms_apart(ExPolygons pieces, const ExPolygon &island, const ExPolygons &below, double distance, double line_width)
{
    const double     max_neck  = scaled<double>(max_neck_length * line_width);
    const double     tolerance = scaled<double>(2. * max_deviation);
    const double     reach     = scaled<double>(distance) + tolerance;
    const ExPolygons deep      = offset_ex(ExPolygons{island}, -scaled<float>(max_notch_depth * line_width));
    Polygons         necks;
    for (const Polygon &outline : to_polygons(pieces)) {
        const Points &points = outline.points;
        for (size_t i = 0; i < points.size(); ++i) {
            // The bottom of a notch is a corner into the material. Growing makes none, only two arms that meet do.
            const Point &notch  = points[i];
            const Vec2d  before = (notch - points[i == 0 ? points.size() - 1 : i - 1]).cast<double>().normalized();
            const Vec2d  after  = (points[i + 1 == points.size() ? 0 : i + 1] - notch).cast<double>().normalized();
            if (cross2(before, after) > -0.05 || std::none_of(deep.begin(), deep.end(), [&notch](const ExPolygon &part) { return part.contains(notch); }))
                continue;
            // The arms are the parts of the layer below the notch is in reach of, unless they are connected around it.
            const Polygon window   = circle(notch, max_neck + reach);
            const Polygon in_reach = circle(notch, reach);
            ExPolygons    arms     = intersection_ex(near(below, get_extents(window)), Polygons{window});
            arms.erase(std::remove_if(arms.begin(), arms.end(), [&in_reach](const ExPolygon &arm) {
                return intersection_ex(ExPolygons{arm}, Polygons{in_reach}).empty(); }), arms.end());
            for (size_t first = 0; first + 1 < arms.size(); ++first)
                for (size_t second = first + 1; second < arms.size(); ++second) {
                    const ExPolygons both = intersection_ex(grow({arms[first]}, distance), grow({arms[second]}, distance));
                    for (const ExPolygon &neck : intersection_ex(both, ExPolygons{island})) {
                        double nearest = max_neck, furthest = 0.;
                        for (const Point &point : neck.contour.points) {
                            const double away = (point - notch).cast<double>().norm();
                            nearest  = std::min(nearest, away);
                            furthest = std::max(furthest, away);
                        }
                        if (nearest <= tolerance && furthest <= max_neck)
                            append(necks, diff(offset(neck, float(tolerance)), below));
                    }
                }
        }
    }
    return necks.empty() ? pieces : diff_ex(pieces, necks);
}

// What a line of twice the radius covers that runs along the inside of the outline.
ExPolygons round_corners(const ExPolygons &expolygons, float radius)
{
    return offset_ex(offset_ex(expolygons, -radius, jtRound, scale_(arc_tolerance)), radius, jtRound, scale_(arc_tolerance));
}

// The parts of `expolygons` that `rounded` lost for being narrow, not those it lost at a corner.
ExPolygons narrow_parts(const ExPolygons &expolygons, const ExPolygons &rounded, float radius)
{
    const Polygons around = offset(rounded, radius);
    ExPolygons     lost   = diff_ex(expolygons, rounded);
    lost.erase(std::remove_if(lost.begin(), lost.end(), [&around](const ExPolygon &part) { return diff_ex(ExPolygons{part}, around).empty(); }), lost.end());
    return lost;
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

ExPolygons limit(const ExPolygons &outline, const ExPolygons &below, double distance, double line_width)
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
        ExPolygons pieces = intersection_ex(ExPolygons{island}, allowed_near);
        if (line_width > 0.)
            pieces = keep_arms_apart(std::move(pieces), island, below, distance, line_width);
        for (ExPolygon &piece : pieces)
            if (lies_on(piece, below) && !offset_ex(piece, -scaled<float>(0.5 * min_island_width)).empty())
                limited.emplace_back(std::move(piece));
    }
    return limited;
}

bool exceeds(const ExPolygons &lines, const ExPolygons &room)
{
    return !offset_ex(diff_ex(lines, room), -scaled<float>(max_deviation)).empty();
}

ExPolygons limit_line_ends(const ExPolygons &outline, const ExPolygons &below, const ExPolygons &held_back, double distance, double line_width)
{
    const float width = scaled<float>(line_width);
    ExPolygons  ends  = narrow_parts(outline, round_corners(outline, width), width);
    append(ends, offset_ex(held_back, scaled<float>(distance)));
    if (ends.empty())
        return outline;
    Polygons beyond;
    // The second radius is for arms that hold a single line only.
    for (const float radius : {0.5f * width, 0.25f * width}) {
        ExPolygons printed = round_corners(below, radius);
        append(printed, narrow_parts(below, printed, radius));
        const ExPolygons room = grow(union_ex(printed), distance);
        ExPolygons       over = diff_ex(round_corners(outline, radius), room);
        over.erase(std::remove_if(over.begin(), over.end(), [&ends](const ExPolygon &part) {
            return offset_ex(ExPolygons{part}, -scaled<float>(max_deviation)).empty() || intersection_ex(ExPolygons{part}, ends).empty(); }), over.end());
        if (!over.empty())
            append(beyond, diff(intersection(to_polygons(outline), offset(over, radius)), room));
    }
    if (beyond.empty() && held_back.empty())
        return outline;
    const ExPolygons pieces = beyond.empty() ? outline : diff_ex(outline, beyond);
    ExPolygons       limited;
    for (const ExPolygon &island : outline)
        for (ExPolygon &piece : keep_arms_apart(intersection_ex(pieces, ExPolygons{island}), island, below, distance, line_width))
            if (lies_on(piece, below) && !offset_ex(piece, -scaled<float>(0.5 * min_island_width)).empty())
                limited.emplace_back(std::move(piece));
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
