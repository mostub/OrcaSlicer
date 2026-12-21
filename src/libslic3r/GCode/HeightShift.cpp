#include "HeightShift.hpp"

#include "libslic3r/AABBTreeLines.hpp"
#include "libslic3r/ClipperUtils.hpp"
#include "libslic3r/Point.hpp"
#include "libslic3r/Polyline.hpp"
#include "libslic3r/libslic3r.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <utility>
#include <vector>

namespace Slic3r {

namespace {

struct Section
{
    double begin;
    double end;
};

// How far along the segment from a to b the point on it closest to p lies.
double along(const Vec2d &a, const Vec2d &b, const Vec2d &p)
{
    const Vec2d  ab = b - a;
    const double l2 = ab.squaredNorm();
    return l2 > 0. ? std::clamp((p - a).dot(ab) / l2, 0., 1.) * std::sqrt(l2) : 0.;
}

} // namespace

bool raise_overlapping_sections(ExtrusionPaths &paths, bool closed, const HeightShift &shift, const Lines &printed)
{
    if (paths.empty() || shift.ramp_height() <= EPSILON)
        return false;
    for (const ExtrusionPath &path : paths)
        if (path.z_contoured || path.polyline.size() < 2)
            return false;
    const double ramp = scale_(shift.ramp_length());

    // The wall as one line, in scaled coordinates: its vertices, the arc length to each, and the width of the segment
    // that ends at each.
    std::vector<Vec2d>  vertices;
    std::vector<double> arc;
    std::vector<double> width;
    for (const ExtrusionPath &path : paths)
        for (const Point3 &p : path.polyline.points) {
            const Vec2d v(double(p.x()), double(p.y()));
            arc.push_back(vertices.empty() ? 0. : arc.back() + (v - vertices.back()).norm());
            vertices.push_back(v);
            width.push_back(scale_(path.width));
        }
    const double length = arc.back();
    // A wall shorter than two ramps stays on the wall level.
    if (length < 2. * ramp)
        return false;

    Lines own;
    own.reserve(vertices.size() - 1);
    for (size_t i = 1; i < vertices.size(); ++i)
        own.emplace_back(Point(vertices[i - 1].cast<coord_t>()), Point(vertices[i].cast<coord_t>()));
    const AABBTreeLines::LinesDistancer<Line> earlier_walls(printed);
    const AABBTreeLines::LinesDistancer<Line> itself(own);

    // Whether the centre line at arc length s lies within r of a wall printed before it, or of its own line at least
    // `away` back along it.
    auto overlaps = [&](const Vec2d &p, double s, double r, double away) {
        const Point point = p.cast<coord_t>();
        if (!printed.empty() && !earlier_walls.all_lines_in_radius(point, r).empty())
            return true;
        for (size_t i : itself.all_lines_in_radius(point, r)) {
            const double behind = s - (arc[i] + along(vertices[i], vertices[i + 1], p));
            // On a loop not where the end comes back to the start.
            if (behind > away && (!closed || length - behind > away))
                return true;
        }
        return false;
    };

    // The raised sections, from samples a quarter of the width apart.
    std::vector<Section> sections;
    bool                 last_overlaps = false;
    for (size_t i = 0; i + 1 < vertices.size(); ++i) {
        const double w = width[i + 1];
        if (w <= 0.)
            continue;
        // Two lines a width w apart overlap by `threshold` where their centre lines are (1 - threshold) w apart. Its own
        // line counts from twice that far behind it on, at least a width, which keeps a corner from meeting itself.
        const double r       = std::max((1. - shift.threshold) * w, double(SCALED_EPSILON));
        const double away    = std::max(w, 2. * r);
        const double segment = arc[i + 1] - arc[i];
        const size_t steps   = std::max<size_t>(1, size_t(std::ceil(segment / (0.25 * w))));
        for (size_t k = i == 0 ? 0 : 1; k <= steps; ++k) {
            const double t = double(k) / double(steps);
            const double s = arc[i] + t * segment;
            const bool   hit = overlaps(vertices[i] + t * (vertices[i + 1] - vertices[i]), s, r, away);
            if (hit && last_overlaps)
                sections.back().end = s;
            else if (hit)
                sections.push_back({ s, s });
            last_overlaps = hit;
        }
    }
    if (sections.empty())
        return false;

    // Sections closer than two ramps merge, so a ramp down never runs into a ramp up.
    std::vector<Section> merged;
    for (const Section &section : sections)
        if (!merged.empty() && section.begin - merged.back().end < 2. * ramp)
            merged.back().end = section.end;
        else
            merged.push_back(section);
    bool everywhere = false;
    if (closed) {
        if (merged.size() > 1 && length - merged.back().end + merged.front().begin < 2. * ramp) {
            merged.front().begin = merged.back().begin - length;
            merged.pop_back();
        }
        everywhere = merged.size() == 1 && length - (merged.front().end - merged.front().begin) < 2. * ramp;
    } else {
        // Without the room for a ramp an open wall starts or ends raised; the travel takes it there.
        const double infinity = std::numeric_limits<double>::infinity();
        if (merged.front().begin < ramp)
            merged.front().begin = -infinity;
        if (merged.back().end > length - ramp)
            merged.back().end = infinity;
    }

    // How far up from the wall level the wall is at arc length s, 0 to 1.
    auto raised = [&](double s) {
        if (everywhere)
            return 1.;
        double up = 0.;
        for (const Section &section : merged)
            for (const double x : { s - length, s, s + length }) {
                if (!closed && x != s)
                    continue;
                if (x >= section.begin && x <= section.end)
                    return 1.;
                up = std::max(up, 1. - (x < section.begin ? section.begin - x : x - section.end) / ramp);
            }
        return up;
    };

    // Points at the ends of each ramp and in between, at most five pieces of at least 0.1 mm.
    std::vector<double> knots;
    if (!everywhere) {
        const size_t pieces = std::clamp<size_t>(size_t(std::floor(shift.ramp_length() / 0.1)), 1, 5);
        for (const Section &section : merged)
            for (size_t k = 0; k <= pieces; ++k)
                for (const double s : { section.begin - ramp + double(k) * ramp / double(pieces),
                                        section.end + double(k) * ramp / double(pieces) }) {
                    if (!std::isfinite(s))
                        continue;
                    const double on_wall = closed ? s - length * std::floor(s / length) : s;
                    if (on_wall > 0. && on_wall < length)
                        knots.push_back(on_wall);
                }
        std::sort(knots.begin(), knots.end());
    }

    const double scaled_epsilon = 10.;
    auto         z_at           = [&](double s) { return scale_(-shift.walls + raised(s) * shift.ramp_height()); };
    size_t       vertex         = 0;
    size_t       knot           = 0;
    for (ExtrusionPath &path : paths) {
        const Points3 &in = path.polyline.points;
        Points3        out;
        out.reserve(in.size() + knots.size());
        for (size_t j = 0; j < in.size(); ++j, ++vertex) {
            if (j > 0) {
                const double s0 = arc[vertex - 1], s1 = arc[vertex];
                while (knot < knots.size() && knots[knot] <= s0 + scaled_epsilon)
                    ++knot;
                for (; knot < knots.size() && knots[knot] < s1 - scaled_epsilon; ++knot) {
                    const Vec2d p = vertices[vertex - 1] + (knots[knot] - s0) / (s1 - s0) * (vertices[vertex] - vertices[vertex - 1]);
                    out.emplace_back(p.x(), p.y(), z_at(knots[knot]));
                }
            }
            out.emplace_back(double(in[j].x()), double(in[j].y()), z_at(arc[vertex]));
        }
        path.polyline.points = std::move(out);
        path.polyline.fitting_result.clear();
        path.z_contoured = true;
    }
    return true;
}

ExtrusionPaths top_round_paths(const ExtrusionPaths &paths, const HeightShift &shift, double layer_height)
{
    ExtrusionPaths out;
    if (layer_height <= 0.)
        return out;
    for (const ExtrusionPath &path : paths) {
        if (!path.z_contoured) {
            out.push_back(path);
            out.back().mm3_per_mm *= shift.walls / layer_height;
            continue;
        }
        const Points3 &points = path.polyline.points;
        auto           flat   = [](const Point3 &p) { return Point3(p.x(), p.y(), coord_t(0)); };
        double         share  = -1.;
        for (size_t i = 1; i < points.size(); ++i) {
            const double depth = -0.5 * unscale<double>(points[i - 1].z() + points[i].z());
            if (i == 1 || std::abs(depth / layer_height - share) > 1e-6) {
                share = depth / layer_height;
                out.emplace_back(Polyline3(Points3{ flat(points[i - 1]) }), path);
                out.back().mm3_per_mm *= share;
                out.back().z_contoured = false;
            }
            out.back().polyline.points.push_back(flat(points[i]));
        }
    }
    return out;
}

ExtrusionPaths clip_paths(const ExtrusionPaths &paths, const ExPolygons &area)
{
    ExtrusionPaths out;
    for (const ExtrusionPath &path : paths) {
        const Polyline polyline = path.polyline.to_polyline();
        if (polyline.points.size() < 2)
            continue;
        // How far along the path a point of it lies, to bring the parts back into print order and direction.
        std::vector<double> start(polyline.points.size(), 0.);
        for (size_t i = 1; i < polyline.points.size(); ++i)
            start[i] = start[i - 1] + (polyline.points[i] - polyline.points[i - 1]).cast<double>().norm();
        auto position = [&](const Point &p) {
            double best = std::numeric_limits<double>::max(), pos = 0.;
            for (size_t i = 1; i < polyline.points.size(); ++i) {
                const Vec2d  a = polyline.points[i - 1].cast<double>(), b = polyline.points[i].cast<double>();
                const double t = along(a, b, p.cast<double>());
                const double d = (a + (b - a).normalized() * t - p.cast<double>()).squaredNorm();
                if ((b - a).squaredNorm() > 0. && d < best) {
                    best = d;
                    pos  = start[i - 1] + t;
                }
            }
            return pos;
        };
        std::vector<std::pair<double, Polyline>> parts;
        for (Polyline &part : intersection_pl(Polylines{ polyline }, area)) {
            if (part.length() < scale_(path.width))
                continue;
            double begin = position(part.first_point()), end = position(part.last_point());
            if (end < begin) {
                part.reverse();
                std::swap(begin, end);
            }
            parts.emplace_back(begin, std::move(part));
        }
        std::sort(parts.begin(), parts.end(), [](const auto &l, const auto &r) { return l.first < r.first; });
        for (auto &[begin, part] : parts) {
            out.push_back(path);
            out.back().polyline = Polyline3(part);
        }
    }
    return out;
}

void append_printed_lines(const ExtrusionPaths &paths, Lines &printed)
{
    for (const ExtrusionPath &path : paths)
        for (size_t i = 1; i < path.polyline.points.size(); ++i)
            printed.emplace_back(path.polyline.points[i - 1].to_point(), path.polyline.points[i].to_point());
}

} // namespace Slic3r
