#ifndef slic3r_ExtrusionProcessor_hpp_
#define slic3r_ExtrusionProcessor_hpp_

// This algorithm is copied from PrusaSlicer, original author is Pavel Mikus(pavel.mikus.mail@seznam.cz)

#include "../WallZones.hpp"
#include "../AABBTreeLines.hpp"
//#include "../SupportSpotsGenerator.hpp"
#include "../libslic3r.h"
#include "../ExtrusionEntity.hpp"
#include "../Layer.hpp"
#include "../Point.hpp"
#include "../SVG.hpp"
#include "../BoundingBox.hpp"
#include "../Polygon.hpp"
#include "../ClipperUtils.hpp"
#include "../Flow.hpp"
#include "../Config.hpp"
#include "../WallLean.hpp"
#include "libslic3r/ExtrusionEntityCollection.hpp"
#include "libslic3r/Line.hpp"
#include "libslic3r/ExPolygon.hpp"

#include <Eigen/Core>
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <limits>
#include <memory>
#include <numeric>
#include <unordered_map>
#include <utility>
#include <optional>
#include <vector>

namespace Slic3r {

template<int Dim> struct ExtendedPoint
{
    Eigen::Matrix<double, Dim, 1, Eigen::DontAlign> position;
    float distance;
    float curvature;
};

// A KNOWN_DISTANCES functor that knows no distances, so every input point is queried.
struct NoKnownDistances
{
    template<typename P> const double *operator()(const P &) const { return nullptr; }
};

// A DISTANCE_CORRECTION functor that leaves every distance as measured.
struct NoDistanceCorrection
{
    template<typename V> double operator()(const V &) const { return 0.; }
};

template<bool SCALED_INPUT, bool ADD_INTERSECTIONS, bool PREV_LAYER_BOUNDARY_OFFSET, bool SIGNED_DISTANCE, bool CURVATURE = true,
         typename POINTS, typename L, typename KNOWN_DISTANCES = NoKnownDistances, typename DISTANCE_CORRECTION = NoDistanceCorrection>
std::vector<ExtendedPoint<L::Dim>> estimate_points_properties(const POINTS&                           input_points,
                                                              const AABBTreeLines::LinesDistancer<L>& unscaled_prev_layer,
                                                              float                                   flow_width,
                                                              float                                   max_line_length = -1.0f,
                                                              float                                   min_distance    = -1.0f,
                                                              // Speed an overhang distance prints at. Without it, interior sampling
                                                              // is skipped and every line over 4mm is split.
                                                              const std::function<float(float)>&      distance_to_speed = {},
                                                              // Overlap (1 - distance / flow_width) at or below which the overhang
                                                              // fan switches on; negative when the fan does not depend on overlap.
                                                              float                                   fan_overlap_threshold = -1.0f,
                                                              // Returns an input point's signed distance if already known, else nullptr.
                                                              const KNOWN_DISTANCES&                  known_distance = KNOWN_DISTANCES{},
                                                              // Subtracted from the distance measured at a position, so a
                                                              // caller can measure against more than the layer below.
                                                              const DISTANCE_CORRECTION&              distance_correction = DISTANCE_CORRECTION{})
{
    bool   looped     = input_points.front() == input_points.back();
    std::function<size_t(size_t,size_t)> get_prev_index = [](size_t idx, size_t count) {
        if (idx > 0) {
            return idx - 1;
        } else
            return idx;
    };
    if (looped) {
        get_prev_index = [](size_t idx, size_t count) {
            if (idx == 0)
                idx = count;
            return --idx;
        };
    };
    std::function<size_t(size_t,size_t)> get_next_index = [](size_t idx, size_t size) {
        if (idx + 1 < size) {
            return idx + 1;
        } else
            return idx;
    };
    if (looped) {
        get_next_index = [](size_t idx, size_t count) {
            if (++idx == count)
                idx = 0;
            return idx;
        };
    };

    using P = typename POINTS::value_type;
    // ORCA:
    // minimum spacing threshold for any newly generated points
    // Setting the minimum spacing to be 25% of the flow width ensures the points are spaced far enough apart
    // to avoid micro stutters while the movement of the print head is still fine-grained enough to maintain
    // print quality.
    double min_spacing = flow_width*0.25;

    using AABBScalar = typename AABBTreeLines::LinesDistancer<L>::Scalar;
    using Vec        = Eigen::Matrix<double, L::Dim, 1, Eigen::DontAlign>;
    if (input_points.empty())
        return {};
    float boundary_offset = PREV_LAYER_BOUNDARY_OFFSET ? 0.5 * flow_width : 0.0f;
    auto  maybe_unscale   = [](const P& p) -> Vec { return SCALED_INPUT ? unscaled(p) : p.template cast<double>(); };

    using Distance = typename AABBTreeLines::LinesDistancer<L>::Floating;
    auto input_distance = [&unscaled_prev_layer, &known_distance](const P &input, const Vec &position) -> Distance {
        if (const double *known = known_distance(input))
            return Distance(*known);
        auto [distance, nearest_line, x] = unscaled_prev_layer.template distance_from_lines_extra<SIGNED_DISTANCE>(
            position.template cast<AABBScalar>());
        return distance;
    };
    // The distance stored with a point: as measured against the layer below, offset and corrected.
    auto point_distance = [boundary_offset, &distance_correction](Distance measured, const Vec &position) {
        return float(measured + boundary_offset - distance_correction(position));
    };
    // A position measured from the queried tree directly.
    auto distance_at = [&unscaled_prev_layer, &point_distance](const Vec &position) {
        auto [distance, nearest_line, x] = unscaled_prev_layer.template distance_from_lines_extra<SIGNED_DISTANCE>(
            position.template cast<AABBScalar>());
        return point_distance(distance, position);
    };

    std::vector<ExtendedPoint<L::Dim>> points;
    points.reserve(input_points.size() * (ADD_INTERSECTIONS ? 1.5 : 1));

    // Whether a point lies outside the layer below, by its distance as measured, before the correction.
    auto outside = [boundary_offset](Distance measured) { return float(measured + boundary_offset) > boundary_offset + EPSILON; };
    bool back_outside = false;
    {
        ExtendedPoint<L::Dim> start_point{maybe_unscale(input_points.front())};
        const Distance measured = input_distance(input_points.front(), start_point.position);
        start_point.distance    = point_distance(measured, start_point.position);
        back_outside            = outside(measured);
        points.push_back(start_point);
    }
    for (size_t i = 1; i < input_points.size(); i++) {
        ExtendedPoint<L::Dim> next_point{maybe_unscale(input_points[i])};
        const Distance measured = input_distance(input_points[i], next_point.position);
        next_point.distance     = point_distance(measured, next_point.position);
        const bool next_outside = outside(measured);

        // Intersection handling
        if (ADD_INTERSECTIONS && back_outside != next_outside) {
            const ExtendedPoint<L::Dim>& prev_point    = points.back();
            auto                         intersections = unscaled_prev_layer.template intersections_with_line<true>(
                L{prev_point.position.template cast<AABBScalar>(), next_point.position.template cast<AABBScalar>()});
            for (const auto &intersection : intersections) {
                ExtendedPoint<L::Dim> p{};
                p.position = intersection.first.template cast<double>();
                p.distance = point_distance(Distance(0), p.position);
                // ORCA: Filter out points that are introduced at intersections if their distance from the previous or next point is not meaningful
                if ((p.position - prev_point.position).norm() > min_spacing &&
                    (next_point.position - p.position).norm() > min_spacing) {
                    points.push_back(p);
                }
            }
        }
        points.push_back(next_point);
        back_outside = next_outside;
    }

    // ORCA: How an overhang distance prints, which is what the passes below compare. A segment is printed at the lower
    // of the speeds at its two ends, and with the overhang fan on if the overlap at either end turns it on. A point
    // added to a path can therefore only change the G-code where it prints at a different speed or fan state from the
    // points either side of it, and the passes below add points there and nowhere else.
    const float width_inv = 1.f / flow_width;
    // Whether an overhang distance turns the overhang fan on. The overlap test check_overhang_fan applies in GCode.cpp.
    auto fan_on = [fan_overlap_threshold, width_inv](float distance) {
        return fan_overlap_threshold >= 0.f && 1.f - distance * width_inv <= fan_overlap_threshold;
    };
    // Whether two overhang distances are interchangeable ie have the same speed (beyond a 1mm/sec threshold that gcode.cpp filters out on) 
    // and the same fan state.
    auto same_speed_and_fan = [&distance_to_speed, &fan_on](float a, float b) {
        return std::abs(distance_to_speed(a) - distance_to_speed(b)) <= 1.f && fan_on(a) == fan_on(b);
    };
    // Whether the first overhang distance prints slower than the second, beyond the 1mm/sec gcode.cpp tolerance, or turns the overhang
    // fan on where the second does not. Against a supported point (overhang distance 0) it tells whether an end is
    // affected by the overhang.
    auto slower_or_cooled = [&distance_to_speed, &fan_on](float a, float b) {
        return distance_to_speed(a) < distance_to_speed(b) - 1.f || (fan_on(a) && !fan_on(b));
    };

    // ORCA: Interior sampling
    // The passes below infer the support under a span from its endpoints alone, so a part that is supported
    // differently from both ends is invisible to them. The outer perimeter of an overhang whose ends are supported by
    // reads as supported along its whole length. Probe the interior, keep the samples the endpoint interpolation fails to predict, 
    // and bisect either side of each one, so a span that is only partly unsupported gets points where its support actually changes 
    // instead of one reading being spread across all of it.
    // Skipped where there is nothing to find: min_distance <= 0 when no overhang can slow this path down, and
    // fan_overlap_threshold < 0 when no overhang switches the fan on. It also needs distance_to_speed to tell which of
    // the points it could add would change the G-code.
    if (PREV_LAYER_BOUNDARY_OFFSET && ADD_INTERSECTIONS && distance_to_speed && (min_distance > 0 || fan_overlap_threshold >= 0.f)) {
        // Probe at least this densely before treating matching samples as evidence that a span is uniform. The
        // segmentation pass below only splits lines of 2mm or more, and every pass here drops points closer
        // together than min_spacing, so finer discovery would not produce a more precise transition.
        const double max_probe_spacing = std::max(2., 4. * min_spacing);
        // A backstop for that length test, which on a non-finite length would never be met.
        constexpr int max_bisection_depth = 10;

        // Part of a segment still to bisect: its positions along the segment and bisections left.
        struct Subspan { double t0, t1; int depth; };

        std::vector<ExtendedPoint<L::Dim>>    sampled_points; // Populated lazily, on the first insertion
        std::vector<std::pair<double, float>> interior;       // Samples of one segment, keyed by position along it
        std::vector<Subspan>                  pending;

        for (size_t point_idx = 0; point_idx + 1 < points.size(); ++point_idx) {
            const ExtendedPoint<L::Dim>& curr     = points[point_idx];
            const ExtendedPoint<L::Dim>& next     = points[point_idx + 1];
            const Vec                    step     = next.position - curr.position;
            const double                 line_len = step.norm();

            interior.clear();
            if (line_len >= max_probe_spacing)
                pending.push_back({0., 1., max_bisection_depth});

            while (!pending.empty()) {
                const Subspan subspan = pending.back();
                pending.pop_back();
                if (subspan.depth <= 0 || (subspan.t1 - subspan.t0) * line_len < max_probe_spacing)
                    continue;

                const double t = 0.5 * (subspan.t0 + subspan.t1);
                const float sampled = distance_at(curr.position + t * step);

                interior.emplace_back(t, sampled);
                pending.push_back({subspan.t0, t, subspan.depth - 1});
                pending.push_back({t, subspan.t1, subspan.depth - 1});
            }

            if (!interior.empty()) {
                std::sort(interior.begin(), interior.end(),
                          [](const std::pair<double, float>& l, const std::pair<double, float>& r) { return l.first < r.first; });
                // Coarse probing keeps every sample it took until this pass can see which ones bracket a speed or
                // fan transition. Matching samples cannot be discarded during discovery: one may be the last
                // supported point before a narrow unsupported pocket found by a later probe.
                size_t kept = 0;
                for (size_t i = 0; i < interior.size(); ++i) {
                    const float sample    = interior[i].second;
                    const bool  at_start  = kept == 0;                     // Nothing kept yet, so the segment's own start precedes it
                    const bool  at_end    = i + 1 == interior.size();      // And nothing follows the last sample but the segment's end
                    const float before    = at_start ? curr.distance : interior[kept - 1].second;
                    const float after     = at_end ? next.distance : interior[i + 1].second;
                    // A sample is worth a point in the path only where it prints differently, in speed or fan state,
                    // from the points either side of it. Differing from one of the segment's own ends is not enough on
                    // its own where the sample is not the slower or cooled of the two: the segmentation pass below
                    // already confines the slowdown and cooling at an end, at a distance taken from how far out that
                    // end is rather than from wherever bisection happened to stop, and a point here would leave the
                    // span beside the end too short for that pass to run at all. Support an end cannot account for,
                    // where the interior is the slower or cooled of the two, is exactly what this pass is here to find.
                    const bool worth_before = !same_speed_and_fan(sample, before) && (!at_start || slower_or_cooled(sample, before));
                    const bool worth_after  = !same_speed_and_fan(sample, after) && (!at_end || slower_or_cooled(sample, after));
                    if (worth_before || worth_after)
                        interior[kept++] = interior[i];
                }
                interior.resize(kept);
            }

            if (!interior.empty() && sampled_points.empty()) {
                sampled_points.reserve(points.size() + 8);
                sampled_points.assign(points.begin(), points.begin() + point_idx + 1);
            }
            if (!sampled_points.empty()) {
                // Only a sub-span of max_probe_spacing or more is ever bisected, so these sit at least
                // 2 * min_spacing apart, and need none of the filtering the passes either side of this one do.
                for (const auto& [t, distance] : interior)
                    sampled_points.push_back({curr.position + t * step, distance});
                sampled_points.push_back(next);
            }
        }
        if (!sampled_points.empty())
            points = std::move(sampled_points);
    }

    // Segmentation handling
    if (PREV_LAYER_BOUNDARY_OFFSET && ADD_INTERSECTIONS) {
        std::vector<ExtendedPoint<L::Dim>> new_points;
        new_points.reserve(points.size() * 2);
        new_points.push_back(points.front());
        for (int point_idx = 0; point_idx < int(points.size()) - 1; ++point_idx) {
            const ExtendedPoint<L::Dim>& curr = points[point_idx];
            const ExtendedPoint<L::Dim>& next = points[point_idx + 1];

            if ((curr.distance > -boundary_offset && curr.distance < boundary_offset + 2.0f) ||
                (next.distance > -boundary_offset && next.distance < boundary_offset + 2.0f)) {
                double line_len = (next.position - curr.position).norm();

                // ORCA: A line prints as slow as its slower end and is cooled if either end is, so an overhang at one
                // end would otherwise slow down or cool the whole line. Split the line so that only the part beside
                // that end prints that way, if the line is reasonably long (2mm or more) and at least one end prints
                // slower or cooled compared with a supported point (overhang distance 0). Deciding on how the end
                // prints, rather than on its overhang distance against min_distance, also catches an end whose overhang
                // distance is exactly where the slowdown begins, such as an outline crossing at half a line width.
                // Without distance_to_speed, split every line over 4mm.
                const bool split_line = distance_to_speed ?
                    line_len >= 2.f && (slower_or_cooled(curr.distance, 0.f) || slower_or_cooled(next.distance, 0.f)) :
                    line_len > 4.0f;
                if (split_line) {
                    // Each end's piece is that end's overhang distance plus 1.5 line widths (3 * boundary_offset) long:
                    // a0 ends the piece beside curr, a1 starts the piece beside next.
                    double a0 = std::clamp((curr.distance + 3 * boundary_offset) / line_len, 0.0, 1.0);
                    double a1 = std::clamp(1.0f - (next.distance + 3 * boundary_offset) / line_len, 0.0, 1.0);
                    double t0 = std::min(a0, a1);
                    double t1 = std::max(a0, a1);

                    // Up to two cut points, in order along the line. Each takes its own overhang distance, so every
                    // piece prints by the overhang distances at its own two ends. t0 >= 1 or t1 <= 0 falls on the
                    // line's own end, so there is no cut. A cut closer than min_spacing to either end of the line is
                    // not meaningful and is filtered out (#6714).
                    ExtendedPoint<L::Dim> cut[2]{};
                    bool                  keep[2] = {false, false};
                    for (int k = 0; k < 2; ++k) {
                        const double t = k == 0 ? t0 : t1;
                        if (k == 0 ? t >= 1.0 : t <= 0.0)
                            continue;
                        const Vec p                  = curr.position + t * (next.position - curr.position);
                        cut[k].position = p;
                        cut[k].distance = distance_at(p);
                        keep[k] = (p - curr.position).norm() > min_spacing && (next.position - p).norm() > min_spacing;
                    }
                    if (distance_to_speed) {
                        // Only keep a cut that changes the G-code: one that prints differently from at least one of the
                        // points either side of it, which are the line's ends or the other cut where that is kept. A cut
                        // that prints like both would only split a move into two identical ones.
                        if (keep[0])
                            keep[0] = !same_speed_and_fan(cut[0].distance, curr.distance) ||
                                      !same_speed_and_fan(cut[0].distance, keep[1] ? cut[1].distance : next.distance);
                        if (keep[1])
                            keep[1] = !same_speed_and_fan(cut[1].distance, keep[0] ? cut[0].distance : curr.distance) ||
                                      !same_speed_and_fan(cut[1].distance, next.distance);
                        // Two cuts closer together than min_spacing would leave a micro segment between them, so only the
                        // first is kept.
                        if (keep[0] && keep[1] && (cut[1].position - cut[0].position).norm() <= min_spacing)
                            keep[1] = false;
                    }
                    for (int k = 0; k < 2; ++k)
                        if (keep[k])
                            new_points.push_back(cut[k]);
                }
            }
            new_points.push_back(next);
        }
        points = std::move(new_points);
    }

    // Maximum line length handling
    if (max_line_length > 0) {
        std::vector<ExtendedPoint<L::Dim>> new_points;
        new_points.reserve(points.size() * 2);
        {
            for (size_t i = 0; i + 1 < points.size(); i++) {
                const ExtendedPoint<L::Dim>& curr = points[i];
                const ExtendedPoint<L::Dim>& next = points[i + 1];
                new_points.push_back(curr);
                double len             = (next.position - curr.position).squaredNorm();
                double t               = sqrt((max_line_length * max_line_length) / len);
                size_t new_point_count = 1.0 / t;
                for (size_t j = 1; j < new_point_count + 1; j++) {
                    Vec pos    = curr.position * (1.0 - j * t) + next.position * (j * t);
                    ExtendedPoint<L::Dim> new_p{};
                    new_p.position = pos;
                    new_p.distance = distance_at(pos);
                    
                    // ORCA: Filter out points that are introduced if their distance from the previous or next point is not meaningful
                    if ((pos - curr.position).norm() > min_spacing && (next.position - pos).norm() > min_spacing) {
                        new_points.push_back(new_p);
                    }
                }
            }
            new_points.push_back(points.back());
        }
        points = std::move(new_points);
    }

    if constexpr (!CURVATURE)
        return points;

    // Curvature calculation
    float accumulated_distance = 0;
    std::vector<float> distances_for_curvature(points.size());
    for (size_t point_idx = 0; point_idx < points.size(); ++point_idx) {
        const ExtendedPoint<L::Dim>& a = points[point_idx];
        const ExtendedPoint<L::Dim>& b = points[get_prev_index(point_idx, points.size())];

        distances_for_curvature[point_idx] = (b.position - a.position).norm();
        accumulated_distance += distances_for_curvature[point_idx];
    }

    if (accumulated_distance > EPSILON)
        for (float window_size : {3.0f, 9.0f, 16.0f}) {
            for (int point_idx = 0; point_idx < int(points.size()); ++point_idx) {
                ExtendedPoint<L::Dim>& current = points[point_idx];

                Vec back_position = current.position;
                {
                    size_t back_point_index = point_idx;
                    float  dist_backwards   = 0;
                    while (dist_backwards < window_size * 0.5 && back_point_index != get_prev_index(back_point_index, points.size())) {
                        float line_dist = distances_for_curvature[get_prev_index(back_point_index, points.size())];
                        if (dist_backwards + line_dist > window_size * 0.5) {
                            back_position = points[back_point_index].position +
                                            (window_size * 0.5 - dist_backwards) *
                                                (points[get_prev_index(back_point_index, points.size())].position -
                                                 points[back_point_index].position)
                                                    .normalized();
                            dist_backwards += window_size * 0.5 - dist_backwards + EPSILON;
                        } else {
                            dist_backwards += line_dist;
                            back_point_index = get_prev_index(back_point_index, points.size());
                        }
                    }
                }

                Vec front_position = current.position;
                {
                    size_t front_point_index = point_idx;
                    float  dist_forwards     = 0;
                    while (dist_forwards < window_size * 0.5 && front_point_index != get_next_index(front_point_index, points.size())) {
                        float line_dist = distances_for_curvature[front_point_index];
                        if (dist_forwards + line_dist > window_size * 0.5) {
                            front_position = points[front_point_index].position +
                                             (window_size * 0.5 - dist_forwards) *
                                                 (points[get_next_index(front_point_index, points.size())].position -
                                                  points[front_point_index].position)
                                                     .normalized();
                            dist_forwards += window_size * 0.5 - dist_forwards + EPSILON;
                        } else {
                            dist_forwards += line_dist;
                            front_point_index = get_next_index(front_point_index, points.size());
                        }
                    }
                }

                float new_curvature = angle((current.position - back_position).template head<2>(),
                                            (front_position - current.position).template head<2>()) /
                                      window_size;
                if (abs(current.curvature) < abs(new_curvature)) {
                    current.curvature = new_curvature;
                }
            }
        }

    return points;
}

struct Point3Hash
{
    size_t operator()(const Vec3crd &pt) const noexcept { return size_t(((89 * 31 + int64_t(pt.x())) * 31 + pt.y()) * 31 + pt.z()); }
};

// The trees of the layer below an object layer, and the signed distances from the layer's perimeter and bridge
// vertices to that layer's outline, computed for ExtrusionQualityEstimator ahead of the G-code generator.
struct PrecomputedOverhangLayer
{
    const PrintObject                                               *object{nullptr};
    const Layer                                                     *layer{nullptr};
    std::shared_ptr<const AABBTreeLines::LinesDistancer<Linef3>>     lower_boundaries;
    std::shared_ptr<const AABBTreeLines::LinesDistancer<CurledLine>> lower_curled_lines;
    std::unordered_map<Point3, double, Point3Hash>                   distances;
};

// `layer` must have a layer below it; leave out `curled_lines` only when no region of `layer` slows down for curled
// perimeters.
inline PrecomputedOverhangLayer precompute_overhang_layer(const PrintObject *object, const Layer &layer, bool curled_lines = true)
{
    PrecomputedOverhangLayer out{object, &layer,
                                 std::make_shared<const AABBTreeLines::LinesDistancer<Linef3>>(to_unscaled_linesf3(layer.lower_layer->lslices)),
                                 curled_lines ? std::make_shared<const AABBTreeLines::LinesDistancer<CurledLine>>(layer.lower_layer->curled_lines) :
                                                nullptr,
                                 {}};
    const AABBTreeLines::LinesDistancer<Linef3> &lower = *out.lower_boundaries;
    auto add_path = [&out, &lower](const ExtrusionPath &path) {
        if (!is_bridge(path.role()) && !is_perimeter(path.role()))
            return;
        for (const Point3 &point : path.polyline.points)
            if (auto [it, inserted] = out.distances.try_emplace(point, 0.); inserted) {
                const Eigen::Matrix<double, 3, 1, Eigen::DontAlign> position = unscaled(point);
                auto [distance, nearest_line, x] = lower.distance_from_lines_extra<true>(position.cast<double>());
                it->second = distance;
            }
    };
    for (const LayerRegion *region : layer.regions()) {
        for_each_extrusion_path(region->perimeters, add_path);
        for_each_extrusion_path(region->fills, add_path);
    }
    return out;
}

struct ProcessedPoint
{
    Point3 p;
    float speed = 1.0f;
    float overlap = 1.0f;
    // Whether curled lines of the layer below slow the piece starting here down.
    bool slowed_for_curled_edges = false;
};

// 3DKG: Splits the path at the borders of the painted wall zones and scales the speed of each piece by the share of its zone.
// A line of this width between two painted faces takes the lower share, see WallZoneMap::share_at().
// Returns the share when the whole path has the same one, which leaves the path unsplit.
inline std::optional<double> apply_wall_zone_speeds(std::vector<ProcessedPoint> &points, const WallZoneMap &zones, double width, const WallZoneValues &shares,
                                                    const WallZoneValues &shifts)
{
    constexpr double sample_spacing   = 0.25; // mm
    constexpr double border_tolerance = 0.01; // mm
    std::vector<ProcessedPoint> out;
    out.reserve(points.size() + 8);
    double first_share = 1., share = 1.;
    bool   uniform = true;
    for (size_t i = 0; i + 1 < points.size(); ++i) {
        const ProcessedPoint &from = points[i], &to = points[i + 1];
        const Vec2d  a = unscaled(from.p).head<2>(), b = unscaled(to.p).head<2>();
        const double length  = (b - a).norm();
        const int    samples = std::max(1, int(std::ceil(length / sample_spacing)));
        const Vec2d  side    = length > 0. ? Vec2d((b.y() - a.y()) / length, (a.x() - b.x()) / length) : Vec2d(1., 0.);
        auto share_at = [&](double t) { return zones.share_at(a + (b - a) * t, side, width, shares, shifts); };
        double t_before = 0.5 / samples;
        share           = share_at(t_before);
        if (i == 0)
            first_share = share;
        uniform = uniform && share == first_share;
        ProcessedPoint start = from;
        for (int k = 1; k < samples; ++k) {
            const double t = (k + 0.5) / samples, next_share = share_at(t);
            if (next_share != share) {
                uniform = false;
                double low = t_before, high = t;
                while ((high - low) * length > border_tolerance) {
                    const double middle = 0.5 * (low + high);
                    (share_at(middle) == share ? low : high) = middle;
                }
                ProcessedPoint border = from;
                border.p = from.p + Point3(((to.p - from.p).cast<double>() * (0.5 * (low + high))).array().round().matrix().cast<coord_t>().eval());
                // The overhang fan runs on a piece whose two ends need it. Both pieces keep the state of the undivided one.
                border.overlap = std::max(from.overlap, to.overlap);
                start.speed    = float(from.speed * share);
                out.emplace_back(start);
                start = border;
                share = next_share;
            }
            t_before = t;
        }
        start.speed = float(from.speed * share);
        out.emplace_back(start);
    }
    if (points.empty())
        return 1.;
    out.emplace_back(points.back());
    out.back().speed = float(points.back().speed * share);
    points = std::move(out);
    return uniform ? std::optional<double>(first_share) : std::nullopt;
}

class ExtrusionQualityEstimator
{
    using Boundaries   = AABBTreeLines::LinesDistancer<Linef3>;
    using CurledLines  = AABBTreeLines::LinesDistancer<CurledLine>;
    std::unordered_map<const PrintObject*, std::shared_ptr<const Boundaries>>  prev_layer_boundaries;
    std::unordered_map<const PrintObject*, std::shared_ptr<const CurledLines>> prev_curled_extrusions;
    // The layers the trees above are built from.
    std::unordered_map<const PrintObject*, const Layer*>                      prev_layer_sources;
    // The layer being generated and the tree of its own outline, built when a wall first asks for its inward lean.
    std::unordered_map<const PrintObject*, const Layer*>                      curr_layers;
    std::unordered_map<const PrintObject*, std::shared_ptr<const Boundaries>> curr_layer_boundaries;
    // 3DKG: With a contour compensation by slope, the outlines of the layer and of the one below before any compensation,
    // built when a wall first asks for its lean.
    struct UncompensatedOutlines
    {
        Boundaries own;
        Boundaries below;
    };
    std::unordered_map<const PrintObject*, std::shared_ptr<const UncompensatedOutlines>> uncompensated_outlines;
    std::vector<PrecomputedOverhangLayer>                                     precomputed_layers;
    const PrintObject                                                        *current_object;

    const PrecomputedOverhangLayer *precomputed_for(const PrintObject *object) const
    {
        auto it = std::find_if(precomputed_layers.begin(), precomputed_layers.end(),
                               [object](const PrecomputedOverhangLayer &layer) { return layer.object == object; });
        return it == precomputed_layers.end() ? nullptr : &*it;
    }

    template<typename T> static const T &or_empty(const std::shared_ptr<const T> &tree)
    {
        static const T empty;
        return tree ? *tree : empty;
    }

    // The outline of the layer being generated, built on first use; nullptr without a layer below to compare it with.
    const Boundaries *own_outline()
    {
        const Layer *layer = curr_layers[current_object];
        if (layer == nullptr || layer->lower_layer == nullptr)
            return nullptr;
        std::shared_ptr<const Boundaries> &own = curr_layer_boundaries[current_object];
        if (!own)
            own = std::make_shared<const Boundaries>(to_unscaled_linesf3(layer->lslices));
        return own.get();
    }

    // nullptr where the walls did not move by their slope, so the outlines as printed give the lean.
    const UncompensatedOutlines *uncompensated()
    {
        const Layer *layer = curr_layers[current_object];
        if (layer == nullptr || layer->lower_layer == nullptr || layer->uncompensated_lslices.empty() ||
            layer->lower_layer->uncompensated_lslices.empty())
            return nullptr;
        std::shared_ptr<const UncompensatedOutlines> &outlines = uncompensated_outlines[current_object];
        if (!outlines)
            outlines = std::make_shared<const UncompensatedOutlines>(
                UncompensatedOutlines{Boundaries(to_unscaled_linesf3(layer->uncompensated_lslices)),
                                      Boundaries(to_unscaled_linesf3(layer->lower_layer->uncompensated_lslices))});
        return outlines.get();
    }

public:
    // 3DKG: A wall counts as vertical while it leans out or in by at most this share of the layer height. It prints at
    // the wall speed there, and the speeds of the thresholds blend from it at this lean.
    static constexpr float vertical_tolerance = WallLean::vertical_tolerance;

    void set_current_object(const PrintObject *object) { current_object = object; }

    // Takes the data computed ahead for the layer about to be generated, replacing the previous layer's.
    void set_precomputed_layers(std::vector<PrecomputedOverhangLayer> &&layers) { precomputed_layers = std::move(layers); }

    // Measures the layer against the layer below it. Not against the layer prepared before it: process_layer() skips
    // layers that need no overhang detection, e.g. where a height range modifier turns overhang speed off.
    void prepare_for_new_layer(const PrintObject * obj, const Layer *layer)
    {
        if (layer == nullptr) return;
        const PrintObject *object = obj;
        const Layer *prev = layer->lower_layer;
        prev_layer_sources[object] = prev;
        curr_layers[object]           = layer;
        curr_layer_boundaries[object] = nullptr;
        uncompensated_outlines[object] = nullptr;
        const PrecomputedOverhangLayer *precomputed = precomputed_for(object);
        if (prev == nullptr) {
            prev_layer_boundaries[object]  = nullptr;
            prev_curled_extrusions[object] = nullptr;
        } else if (precomputed != nullptr && precomputed->layer == layer) {
            prev_layer_boundaries[object]  = precomputed->lower_boundaries;
            prev_curled_extrusions[object] = precomputed->lower_curled_lines;
        } else {
            prev_layer_boundaries[object]  = std::make_shared<const Boundaries>(to_unscaled_linesf3(prev->lslices));
            prev_curled_extrusions[object] = std::make_shared<const CurledLines>(prev->curled_lines);
        }
    }

    std::vector<ProcessedPoint> estimate_extrusion_quality(const ExtrusionPath                &path,
                                                           const ConfigOptionPercents         &overlaps,
                                                           const ConfigOptionFloatsOrPercents &speeds,
                                                           float                               ext_perimeter_speed,
                                                           float                               original_speed,
                                                           bool								   slowdown_for_curled_edges,
                                                           // Overlap at or below which the overhang fan switches on; negative when the fan
                                                           // does not depend on overlap.
                                                           float                               fan_overlap_threshold = -1.0f,
                                                           // 3DKG: Whether to measure the overhang between the outlines, see below.
                                                           bool                                between_outlines = false)
    {
        size_t                               speed_sections_count = std::min(overlaps.values.size(), speeds.values.size());
        std::vector<std::pair<float, float>> speed_sections;
        
        
        
        for (size_t i = 0; i < speed_sections_count; i++) {
            float distance = path.width * (1.0 - (overlaps.get_at(i) / 100.0));
            float speed    = speeds.get_at(i).percent ? (ext_perimeter_speed * speeds.get_at(i).value / 100.0) : speeds.get_at(i).value;
            speed_sections.push_back({distance, speed});
        }
        std::sort(speed_sections.begin(), speed_sections.end(),
                  [](const std::pair<float, float> &a, const std::pair<float, float> &b) { 
                    if (a.first == b.first) {
                        return a.second > b.second;
                    }
                    return a.first < b.first; });

        std::pair<float, float> last_section{INFINITY, 0};
        for (auto &section : speed_sections) {
            if (section.first == last_section.first) {
                section.second = last_section.second;
            } else {
                last_section = section;
            }
        }
        
        // Orca: Find the smallest overhang distance where speed adjustments begin: where a section prints slower than
        // this path. Only whether there is one is used, to turn interior sampling on.
        float smallest_distance_with_lower_speed = std::numeric_limits<float>::infinity(); // Initialize to a large value
        bool found = false;
        for (const auto& section : speed_sections) {
            if (section.first > 0.f && section.second < original_speed) {
                if (section.first < smallest_distance_with_lower_speed) {
                    smallest_distance_with_lower_speed = section.first;
                    found = true;
                }
            }
        }

        // If no overhang distance slows this path down, -1 turns interior sampling off unless the overhang fan can switch.
        // Lines are only split where an end prints slower or cooled, so here only a fan switch splits them.
        if (!found)
            smallest_distance_with_lower_speed=-1.f;

        // Orca: Pass to the point properties estimator the smallest ovehang distance that triggers a slowdown (smallest_distance_with_lower_speed)
        auto calculate_speed = [&speed_sections, &original_speed](float distance) {
            float final_speed;
            if (distance <= speed_sections.front().first) {
                final_speed = original_speed;
            } else if (distance >= speed_sections.back().first) {
                final_speed = speed_sections.back().second;
            } else {
                size_t section_idx = 0;
                while (distance > speed_sections[section_idx + 1].first) {
                    section_idx++;
                }
                float t = (distance - speed_sections[section_idx].first) /
                          (speed_sections[section_idx + 1].first - speed_sections[section_idx].first);
                t           = std::clamp(t, 0.0f, 1.0f);
                final_speed = (1.0f - t) * speed_sections[section_idx].second + t * speed_sections[section_idx + 1].second;
            }
            return round(final_speed);
        };

        // ORCA: The speed sections are built from ext_perimeter_speed, which can be above the speed this path prints at
        // (original_speed, e.g. held down by resonance avoidance). Every segment is capped at original_speed below, so
        // overhang distances whose speeds differ only above it print the same and must not count as a speed change when
        // the path is split.
        auto effective_speed = [&calculate_speed, original_speed](float distance) {
            return std::min(calculate_speed(distance), original_speed);
        };

        // Precomputed distances hold only if they were measured against the layer prev_layer_boundaries is built from.
        // With a contour compensation by slope, the overhang between the outlines is that of the uncompensated ones.
        const UncompensatedOutlines *const                    raw   = between_outlines ? uncompensated() : nullptr;
        const std::unordered_map<Point3, double, Point3Hash> *known = nullptr;
        if (const PrecomputedOverhangLayer *precomputed = precomputed_for(current_object);
            raw == nullptr && precomputed != nullptr && precomputed->layer->lower_layer == prev_layer_sources[current_object])
            known = &precomputed->distances;
        const Boundaries  &prev_boundaries = raw != nullptr ? raw->below : or_empty(prev_layer_boundaries[current_object]);
        const CurledLines &prev_curled     = or_empty(prev_curled_extrusions[current_object]);
        auto known_distance = [known](const Point3 &point) -> const double * {
            if (known == nullptr)
                return nullptr;
            auto it = known->find(point);
            return it == known->end() ? nullptr : &it->second;
        };

        // 3DKG: Measured against the layer below alone, the overhang of a position is how far it lies beyond that layer's
        // outline, plus half the path width. Of a vertical outer wall that reads a little more than 0 where the line
        // reaches out past its own layer's outline, as its width is more than its spacing from the next wall. Between
        // the outlines, that reach is taken off: the overhang is how far this layer's outline lies beyond the one below,
        // 0 for a vertical wall whatever its line width. A wall further in, which does not reach its own outline, keeps
        // the overhang of the line itself, which is less.
        const Boundaries *own        = between_outlines ? own_outline() : nullptr;
        const double      half_width = 0.5 * path.width;
        // The line lies in the compensated outline as it would in the uncompensated one without the compensation, so what
        // the wall moved is taken off too.
        auto reach_past_own_outline = [own, raw, half_width](const Vec3d &position) {
            if (own == nullptr)
                return 0.;
            const Vec3d  planar(position.x(), position.y(), 0.);
            const double to_own = own->distance_from_lines<true>(planar);
            if (!std::isfinite(to_own))
                return 0.;
            const double moved = raw != nullptr ? raw->own.distance_from_lines<true>(planar) - to_own : 0.;
            return std::max(0., to_own + half_width) + moved;
        };

        std::vector<ExtendedPoint<3>> extended_points =
            estimate_points_properties<true, true, true, true, false>(path.polyline.points, prev_boundaries, path.width, -1,
                                                               smallest_distance_with_lower_speed, effective_speed, fan_overlap_threshold,
                                                               known_distance, reach_past_own_outline);
        const auto width_inv = 1.0f / path.width;
        std::vector<ProcessedPoint> processed_points;
        processed_points.reserve(extended_points.size());
        for (size_t i = 0; i < extended_points.size(); i++) {
            const ExtendedPoint<3>& curr = extended_points[i];
            const ExtendedPoint<3>& next = extended_points[i + 1 < extended_points.size() ? i + 1 : i];

            float artificial_distance_to_curled_lines = 0.0;
            if(slowdown_for_curled_edges) {
            	// The following code artifically increases the distance to provide slowdown for extrusions that are over curled lines
            	const double dist_limit = 10.0 * path.width;
				{
                    Vec3d middle       = 0.5 * (curr.position + next.position);
                    auto  line_indices = prev_curled.all_lines_in_radius(Point::new_scale(middle),
                                                                                                    scale_(dist_limit));
                    if (!line_indices.empty()) {
                        double len = (next.position - curr.position).norm();
                        // For long lines, there is a problem with the additional slowdown. If by accident, there is small curled line near the middle of this long line
                    	//  The whole segment gets slower unnecesarily. For these long lines, we do additional check whether it is worth slowing down.
                    	// NOTE that this is still quite rough approximation, e.g. we are still checking lines only near the middle point
                    	// TODO maybe split the lines into smaller segments before running this alg? but can be demanding, and GCode will be huge
                    	if (len > 2) {
                            Vec2d dir   = Vec2d(next.position.head<2>() - curr.position.head<2>()) / len;
                            Vec2d right = Vec2d(-dir.y(), dir.x());

                            Polygon box_of_influence = {
                                scaled(Vec2d(curr.position.head<2>() + right * dist_limit)),
                                scaled(Vec2d(next.position.head<2>() + right * dist_limit)),
                                scaled(Vec2d(next.position.head<2>() - right * dist_limit)),
                                scaled(Vec2d(curr.position.head<2>() - right * dist_limit)),
                            };

                            double projected_lengths_sum = 0;
                            for (size_t idx : line_indices) {
                                const CurledLine& line   = prev_curled.get_line(idx);
                                Lines             inside = intersection_ln({{line.a, line.b}}, {box_of_influence});
                            	if (inside.empty())
                                	continue;
                            	double projected_length = abs(dir.dot(unscaled(Vec2d((inside.back().b - inside.back().a).cast<double>()))));
                            	projected_lengths_sum += projected_length;
                            }
                            if (projected_lengths_sum < 0.4 * len) {
                                line_indices.clear();
                            }
                        }
                    
                    	for (size_t idx : line_indices) {
                        	const CurledLine &line                 = prev_curled.get_line(idx);
                        	float             distance_from_curled = unscaled(line_alg::distance_to(line, Point::new_scale(middle)));
                        	float             dist                 = path.width * (1.0 - (distance_from_curled / dist_limit)) *
                                     (1.0 - (distance_from_curled / dist_limit)) *
                                     (line.curled_height / (path.height * 10.0f)); // max_curled_height_factor from SupportSpotGenerator
                        	artificial_distance_to_curled_lines = std::max(artificial_distance_to_curled_lines, dist);
                    	}
                    }
                }
            }	

            float extrusion_speed = std::min(calculate_speed(curr.distance), calculate_speed(next.distance));
            // ORCA: Clamp resulting speed to lowest of calculated speed based on the overhang values and the current speed
            // Fixes bug where resulting overhang speed is higher than the current speed due to (for example) volumetric flow limits.
            extrusion_speed = std::min(extrusion_speed, original_speed);
            
            bool slowed_for_curled = false;
            if(slowdown_for_curled_edges) {
                float curled_speed = calculate_speed(artificial_distance_to_curled_lines);
                slowed_for_curled  = curled_speed < original_speed - 0.5f; // the speeds are rounded
            	extrusion_speed       = std::min(curled_speed, extrusion_speed); // adjust extrusion speed based on what is smallest - the calculated overhang speed or the artificial curled speed
            }
            
            float overlap = std::min(1 - (curr.distance+artificial_distance_to_curled_lines) * width_inv, 1 - (next.distance+artificial_distance_to_curled_lines) * width_inv);

            processed_points.push_back({Point3(scaled(curr.position)), extrusion_speed, overlap, slowed_for_curled});
        }
        return processed_points;
    }

    // 3DKG: Sets the speed of a wall, whose speeds estimate_extrusion_quality() computed into `points`, where it leans inward:
    // where the outline of this layer lies inside that of the layer below. The lean at a position is measured at the
    // nearest point of this layer's outline, the face the wall stands on: how far the outline below lies beyond it,
    // straight out from the face, as a share of `layer_height`. Neither the opposite face of a thin wall nor the face
    // around a corner, which can be nearer to the line than the outline below, changes it. A vertical wall leans by 0
    // whatever its place in the wall and its line width, and a wall that sticks out leans by less than 0, which leaves it
    // to the overhang speeds.
    // Each piece of the path, which prints at the speed of the point it starts at, is measured inside it, at its middle
    // and about every 2mm along a longer one, and prints at the lowest speed found there. Not at its ends: at a corner
    // of the wall the nearest face can be the one beyond the corner, and an end shared with the piece on that face would
    // carry its speed over.
    // An inward speed below the wall speed only lowers a piece further. One above it speeds a piece up past
    // `original_speed`, the speed the path prints at, only with `may_speed_up` and where no curled edge slows the piece
    // down. An overhang that slows the piece down keeps it slow unless it is the overhang of the opposite face of a thin
    // wall: the line lies on the layer below up to its middle at least, and does not reach that face itself.
    void apply_inward_lean(std::vector<ProcessedPoint> &points, float path_width, float layer_height, float wall_speed,
                           float speed_25, float speed_100, float original_speed, bool may_speed_up)
    {
        if (points.size() < 2 || layer_height <= 0.f)
            return;
        const Boundaries *printed = own_outline();
        if (printed == nullptr)
            return;
        const UncompensatedOutlines *const raw   = uncompensated();
        const Boundaries *const            own   = raw != nullptr ? &raw->own : printed;
        const Boundaries                  &below = raw != nullptr ? raw->below : or_empty(prev_layer_boundaries[current_object]);

        struct Lean
        {
            float share = 0.f; // of the layer height
            // Whether the line is held by the layer below and is not the wall of the opposite face too.
            bool held = false;
        };
        auto lean_at = [&](const Vec2d &position) {
            Vec3d planar(position.x(), position.y(), 0.);
            const auto [to_own, line_idx, face] = own->distance_from_lines_extra<true>(planar);
            Lean lean;
            if (!std::isfinite(to_own))
                return lean;
            const double to_face = (face - planar).norm();
            const Vec3d  outward = to_face > EPSILON ? Vec3d((to_own < 0. ? 1. : -1.) / to_face * (face - planar)) : Vec3d(Vec3d::Zero());
            // Where the line lies in the outline it is measured in: back by what the compensation by slope moved the wall.
            if (raw != nullptr)
                if (const double to_printed = printed->distance_from_lines<true>(planar); std::isfinite(to_printed))
                    planar += (to_printed - to_own) * outward;
            const double offset  = WallLean::inward_offset(below, face, outward, layer_height);
            if (!std::isfinite(offset))
                return lean;
            if (offset > vertical_tolerance * layer_height && to_face > EPSILON) {
                const Vec3d inner_edge = planar - 0.5 * path_width * outward;
                lean.held = below.distance_from_lines<true>(planar) <= 0. &&
                            own->distance_from_lines<true>(inner_edge) < -0.1 * path_width;
            }
            lean.share = float(offset / layer_height);
            return lean;
        };
        constexpr double sample_spacing = 2.; // mm
        for (size_t i = 0; i + 1 < points.size(); ++i) {
            const Vec2d  a          = unscaled(points[i].p).head<2>();
            const Vec2d  b          = unscaled(points[i + 1].p).head<2>();
            const int    samples    = std::max(1, int(std::ceil((b - a).norm() / sample_spacing)));
            float        lean_speed = std::numeric_limits<float>::max();
            bool         held       = true;
            for (int k = 0; k < samples; ++k) {
                const Lean lean = lean_at(a + (b - a) * ((k + 0.5) / samples));
                lean_speed      = std::min(lean_speed, WallLean::inward_value(lean.share, wall_speed, speed_25, speed_100));
                held            = held && lean.held;
            }
            const bool speeds_up = lean_speed > wall_speed;
            lean_speed           = std::round(lean_speed);
            // The speeds in `points` are rounded, so one within 0.5 of original_speed is not slowed down.
            const bool full_speed = points[i].speed >= original_speed - 0.5f || (held && !points[i].slowed_for_curled_edges);
            if (speeds_up && may_speed_up && lean_speed > original_speed && full_speed)
                points[i].speed = lean_speed;
            else
                points[i].speed = std::min(points[i].speed, lean_speed);
        }
    }
};

} // namespace Slic3r

#endif // slic3r_ExtrusionProcessor_hpp_
