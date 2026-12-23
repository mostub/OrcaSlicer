#include "GapFillByThreshold.hpp"

#include "BoundingBox.hpp"
#include "ClipperUtils.hpp"
#include "Geometry/MedialAxis.hpp"
#include "Line.hpp"
#include "OuterWallOverlap.hpp"
#include "Point.hpp"
#include "libslic3r.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <utility>
#include <vector>

namespace Slic3r {

namespace {

constexpr int INFILL = -1; // wider than the upper threshold
constexpr int WALL   = -2; // filled by the next wall

// A point of the middle between two walls and the distance of their centre lines there.
struct AxisPoint
{
    Vec2d  pos;
    double width;
};

using MiddleLine = std::vector<AxisPoint>;

// Consecutive segments of an axis with the same number of lines, from point `begin` to point `end`.
struct Run
{
    size_t begin;
    size_t end;
    int    lines;
    double length;
    double width; // the mean
};

double length_of(const MiddleLine &axis, size_t begin, size_t end)
{
    double length = 0.;
    for (size_t i = begin; i < end; ++ i)
        length += (axis[i + 1].pos - axis[i].pos).norm();
    return length;
}

// The axis with a point wherever the number of lines may change, and none further apart than `step`.
MiddleLine subdivide(const ThickPolyline &polyline, const GapFillThresholds &thresholds, double step)
{
    MiddleLine axis;
    for (size_t i = 0; i + 1 < polyline.points.size(); ++ i) {
        const Vec2d  a       = polyline.points[i].cast<double>();
        const Vec2d  b       = polyline.points[i + 1].cast<double>();
        const double width_a = polyline.width[2 * i];
        const double width_b = polyline.width[2 * i + 1];
        std::vector<double> cuts;
        auto cut_at = [&cuts, width_a, width_b](double width) {
            if ((width_a < width) != (width_b < width))
                cuts.push_back((width - width_a) / (width_b - width_a));
        };
        const double tolerance = scaled<double>(outer_wall_fit_tolerance);
        cut_at(thresholds.wall_width + thresholds.from - tolerance);
        cut_at(thresholds.wall_width + thresholds.to + tolerance);
        for (int n = 1; n * thresholds.line_width < thresholds.to; ++ n)
            cut_at(thresholds.wall_width + n * thresholds.line_width + tolerance);
        const int steps = int(std::ceil((b - a).norm() / step));
        for (int s = 1; s < steps; ++ s)
            cuts.push_back(double(s) / steps);
        std::sort(cuts.begin(), cuts.end());
        if (axis.empty())
            axis.push_back({ a, width_a });
        for (const double t : cuts)
            if (const Vec2d p = a + t * (b - a); (p - axis.back().pos).norm() > SCALED_EPSILON && (b - p).norm() > SCALED_EPSILON)
                axis.push_back({ p, width_a + t * (width_b - width_a) });
        if ((b - axis.back().pos).norm() > 1.)
            axis.push_back({ b, width_b });
    }
    return axis;
}

// Joins neighbours of the same number of lines.
void join_equal(std::vector<Run> &runs)
{
    for (size_t i = 0; i + 1 < runs.size();)
        if (Run &a = runs[i], &b = runs[i + 1]; a.lines == b.lines) {
            a.width = (a.width * a.length + b.width * b.length) / std::max(a.length + b.length, 1.);
            a.length += b.length;
            a.end = b.end;
            runs.erase(runs.begin() + i + 1);
        } else
            ++ i;
}

// A run too short to stand on its own takes the number of lines beside it: the room between two walls is a little
// wider at each bend, and the outline of a round wall is a polygon. A run the next wall fills stays.
void absorb_short_runs(std::vector<Run> &runs, double line_width)
{
    for (;;) {
        size_t shortest = runs.size();
        for (size_t i = 0; i < runs.size(); ++ i) {
            const Run *before = i > 0 && runs[i - 1].lines != WALL ? &runs[i - 1] : nullptr;
            const Run *after  = i + 1 < runs.size() && runs[i + 1].lines != WALL ? &runs[i + 1] : nullptr;
            if (runs[i].lines == WALL || (before == nullptr && after == nullptr))
                continue;
            const bool   between_equal = before != nullptr && after != nullptr && before->lines == after->lines;
            const double limit         = between_equal ? std::max(line_width, 1.2 * runs[i].width) : line_width;
            if (runs[i].length < limit && (shortest == runs.size() || runs[i].length < runs[shortest].length))
                shortest = i;
        }
        if (shortest == runs.size())
            return;
        const bool has_before = shortest > 0 && runs[shortest - 1].lines != WALL;
        const bool has_after  = shortest + 1 < runs.size() && runs[shortest + 1].lines != WALL;
        const bool use_before = has_before && (! has_after || runs[shortest - 1].length >= runs[shortest + 1].length);
        runs[shortest].lines  = runs[use_before ? shortest - 1 : shortest + 1].lines;
        join_equal(runs);
    }
}

// The points of a run that matter for its shape.
MiddleLine simplify(const MiddleLine &axis, const Run &run, double tolerance)
{
    Points points;
    for (size_t i = run.begin; i <= run.end; ++ i)
        points.emplace_back(axis[i].pos.cast<coord_t>());
    // A run around would collapse to its first point: its two halves are simplified.
    const size_t middle = points.size() / 2;
    Points       kept   = MultiPoint::_douglas_peucker(Points(points.begin(), points.begin() + middle + 1), tolerance);
    const Points second = MultiPoint::_douglas_peucker(Points(points.begin() + middle, points.end()), tolerance);
    kept.insert(kept.end(), second.begin() + (second.empty() ? 0 : 1), second.end());
    MiddleLine   out;
    size_t next = 0;
    for (size_t i = 0; i < points.size() && next < kept.size(); ++ i)
        if (points[i] == kept[next]) {
            out.push_back(axis[run.begin + i]);
            ++ next;
        }
    if (out.size() < 2)
        out = { axis[run.begin], axis[run.end] };
    return out;
}

Vec2d left_of(const Vec2d &a, const Vec2d &b)
{
    const Vec2d d = (b - a).normalized();
    return { -d.y(), d.x() };
}

// Direction and length of the shift of each point by 1 to the left, so that the segments stay 1 apart.
std::vector<Vec2d> left_shifts(const MiddleLine &axis, bool closed)
{
    std::vector<Vec2d> shifts;
    for (size_t i = 0; i < axis.size(); ++ i) {
        const bool   first  = i == 0;
        const bool   last   = i + 1 == axis.size();
        const Vec2d  before = ! first ? left_of(axis[i - 1].pos, axis[i].pos) :
                              closed  ? left_of(axis[axis.size() - 2].pos, axis.back().pos) : left_of(axis[0].pos, axis[1].pos);
        const Vec2d  after  = ! last  ? left_of(axis[i].pos, axis[i + 1].pos) :
                              closed  ? left_of(axis[0].pos, axis[1].pos) : before;
        shifts.emplace_back((before + after) / std::max(1. + before.dot(after), 0.4));
    }
    return shifts;
}

void shorten_start(MiddleLine &line, double length)
{
    while (line.size() > 2 && (line[1].pos - line[0].pos).norm() <= length) {
        length -= (line[1].pos - line[0].pos).norm();
        line.erase(line.begin());
    }
    if (const double first = (line[1].pos - line[0].pos).norm(); length < first)
        line[0] = { line[0].pos + length / first * (line[1].pos - line[0].pos),
                    line[0].width + length / first * (line[1].width - line[0].width) };
}

double distance_to_walls(const Lines &walls, const Vec2d &point)
{
    const Point p      = point.cast<coord_t>();
    double      nearest = std::numeric_limits<double>::max();
    for (const Line &wall : walls)
        nearest = std::min(nearest, wall.distance_to(p));
    return nearest;
}

// Whether the room gets wide beyond the end of its middle line, where the walls no longer face each other closely
// enough, instead of ending at a wall across it.
bool opens_wide(const ExPolygon &region, const Lines &walls, const AxisPoint &end, const AxisPoint &before)
{
    const Vec2d beyond = end.pos + 0.5 * end.width * (end.pos - before.pos).normalized();
    return region.contains(beyond.cast<coord_t>()) && distance_to_walls(walls, beyond) > 0.25 * end.width;
}

} // namespace

int gap_fill_line_count(double gap, const GapFillThresholds &thresholds)
{
    const double tolerance = scaled<double>(outer_wall_fit_tolerance);
    if (gap > thresholds.to + tolerance)
        return INFILL;
    if (gap < thresholds.from - tolerance)
        return 0;
    return std::max(1, int(std::ceil((gap - tolerance) / thresholds.line_width)));
}

void gap_fill_by_threshold(const ExPolygons &region, const Polygons &walls_inside, const GapFillThresholds &thresholds,
                           GapFillByThreshold &out)
{
    const double min_width = scaled<double>(0.02);
    // Bends are wider than the straight room beside them, so look at more than the thresholds take.
    const double max_width = 1.3 * (thresholds.wall_width + std::max(thresholds.to, thresholds.from));
    if (max_width <= min_width || thresholds.line_width <= 0.)
        return;
    const double tolerance = scaled<double>(0.0125);

    for (const ExPolygon &expolygon : region) {
        ThickPolylines axes;
        Geometry::MedialAxis(min_width, max_width, expolygon).build(&axes);
        if (axes.empty())
            continue;
        const Lines    walls  = expolygon.lines();
        const Polygons inside = walls_inside.empty() ? Polygons() :
            ClipperUtils::clip_clipper_polygons_with_subject_bbox(walls_inside, get_extents(expolygon).inflated(SCALED_EPSILON));

        for (const ThickPolyline &polyline : axes) {
            MiddleLine axis = subdivide(polyline, thresholds, 0.25 * thresholds.line_width);
            if (axis.size() < 2)
                continue;
            const bool closed = polyline.points.size() > 3 && polyline.first_point() == polyline.last_point();

            auto lines_of = [&axis, &inside, &thresholds](size_t i) {
                const Vec2d middle = 0.5 * (axis[i].pos + axis[i + 1].pos);
                if (! inside.empty()) {
                    const Point p = middle.cast<coord_t>();
                    int         winding = 0;
                    for (const Polygon &polygon : inside)
                        if (polygon.contains(p))
                            winding += polygon.is_counter_clockwise() ? 1 : -1;
                    if (winding > 0)
                        return WALL;
                }
                return gap_fill_line_count(0.5 * (axis[i].width + axis[i + 1].width) - thresholds.wall_width, thresholds);
            };
            std::vector<int> lines;
            for (size_t i = 0; i + 1 < axis.size(); ++ i)
                lines.push_back(lines_of(i));
            if (closed)
                // Start where the number of lines changes, so that no run is cut in two.
                for (size_t i = 1; i < lines.size(); ++ i)
                    if (lines[i] != lines[i - 1]) {
                        axis.pop_back();
                        std::rotate(axis.begin(), axis.begin() + i, axis.end());
                        axis.push_back(axis.front());
                        std::rotate(lines.begin(), lines.begin() + i, lines.end());
                        break;
                    }

            std::vector<Run> runs;
            for (size_t i = 0; i < lines.size(); ++ i)
                runs.push_back({ i, i + 1, lines[i], length_of(axis, i, i + 1), 0.5 * (axis[i].width + axis[i + 1].width) });
            join_equal(runs);
            absorb_short_runs(runs, thresholds.line_width);
            // Shorter than its room is wide: a dent in a wall or a small pocket, nothing two walls face each other along.
            if (runs.size() == 1 && ! closed && runs.front().length < 0.5 * runs.front().width)
                continue;
            for (Run &run : runs)
                if (run.lines > 0 && run.length < thresholds.min_length)
                    run.lines = INFILL;

            for (size_t r = 0; r < runs.size(); ++ r) {
                const Run &run = runs[r];
                if (run.lines < 0)
                    continue;
                MiddleLine       part   = simplify(axis, run, tolerance);
                const bool around = closed && runs.size() == 1;
                // Where the axis ends before a wall across it, it ends half its room before that wall.
                const bool ends_before = ! closed && run.begin == 0 && polyline.endpoints.first;
                const bool ends_after  = ! closed && run.end + 1 == axis.size() && polyline.endpoints.second;
                const bool wall_before = ends_before && ! opens_wide(expolygon, walls, part[0], part[1]);
                const bool wall_after  = ends_after && ! opens_wide(expolygon, walls, part.back(), part[part.size() - 2]);
                const bool infill_before = r > 0 ? runs[r - 1].lines == INFILL : ends_before && ! wall_before;
                const bool infill_after  = r + 1 < runs.size() ? runs[r + 1].lines == INFILL : ends_after && ! wall_after;
                const bool goes_on_before = ends_before ? false : r == 0 ? ! around : runs[r - 1].lines >= 0;
                const bool goes_on_after  = ends_after ? false : r + 1 == runs.size() ? ! around : runs[r + 1].lines >= 0;

                // The room between the walls, as wide as it is along the way.
                {
                    MiddleLine room = part;
                    if (wall_before)
                        room.insert(room.begin(), { part[0].pos + 0.5 * part[0].width * (part[0].pos - part[1].pos).normalized(), part[0].width });
                    if (wall_after) {
                        const AxisPoint &end = part.back(), &before = part[part.size() - 2];
                        room.push_back({ end.pos + 0.5 * end.width * (end.pos - before.pos).normalized(), end.width });
                    }
                    const double overlap = run.lines > 0 ? std::min(thresholds.overlap, run.length / 3.) : 0.;
                    if (infill_before)
                        shorten_start(room, overlap);
                    if (infill_after) {
                        std::reverse(room.begin(), room.end());
                        shorten_start(room, overlap);
                        std::reverse(room.begin(), room.end());
                    }
                    const double margin = scaled<double>(0.01);
                    for (size_t i = 0; i + 1 < room.size(); ++ i) {
                        const Vec2d side = left_of(room[i].pos, room[i + 1].pos);
                        const Vec2d a    = (0.5 * room[i].width + margin) * side;
                        const Vec2d b    = (0.5 * room[i + 1].width + margin) * side;
                        out.covered.emplace_back(Points{ (room[i].pos - a).cast<coord_t>(), (room[i + 1].pos - b).cast<coord_t>(),
                                                         (room[i + 1].pos + b).cast<coord_t>(), (room[i].pos + a).cast<coord_t>() });
                    }
                    for (size_t i = 0; i < room.size(); ++ i)
                        if (i == 0 ? goes_on_before || around : i + 1 == room.size() ? goes_on_after : true) {
                            Polygon circle;
                            for (int k = 0; k < 32; ++ k)
                                circle.points.emplace_back((room[i].pos + (0.5 * room[i].width + margin) *
                                    Vec2d(std::cos(k * PI / 16.), std::sin(k * PI / 16.))).cast<coord_t>());
                            out.covered.emplace_back(std::move(circle));
                        }
                }
                if (run.lines == 0)
                    continue;

                // The lines share the gap evenly, so the outer ones lie half their distance from the walls' edges. They
                // end as far from a wall across the gap.
                auto line_distance = [&run, &thresholds](double width) { return (width - thresholds.wall_width) / run.lines; };
                auto lengthen = [&](AxisPoint &end, const AxisPoint &before) {
                    const double distance = line_distance(end.width);
                    const double keep     = 0.5 * (thresholds.wall_width + distance);
                    const Vec2d  longer   = end.pos + (0.5 * end.width - keep) * (end.pos - before.pos).normalized();
                    if (0.5 * end.width > keep && distance_to_walls(walls, longer) > 0.9 * keep)
                        end.pos = longer;
                };
                if (run.lines > 1 && wall_before)
                    lengthen(part.front(), part[1]);
                if (run.lines > 1 && wall_after)
                    lengthen(part.back(), part[part.size() - 2]);

                const std::vector<Vec2d> shifts = left_shifts(part, around);
                for (int k = 0; k < run.lines; ++ k) {
                    Polyline line;
                    for (size_t i = 0; i < part.size(); ++ i) {
                        const double shift = (k - 0.5 * (run.lines - 1)) * line_distance(part[i].width);
                        line.points.emplace_back((part[i].pos + shift * shifts[i]).cast<coord_t>());
                    }
                    if (around)
                        line.points.back() = line.points.front();
                    line.remove_duplicate_points();
                    // Neighbours run to and fro, so the next line starts beside the end of the last one.
                    if (k % 2 == 1)
                        line.reverse();
                    if (line.points.size() >= 2)
                        out.lines.emplace_back(std::move(line));
                }
            }
        }
    }
}

} // namespace Slic3r
