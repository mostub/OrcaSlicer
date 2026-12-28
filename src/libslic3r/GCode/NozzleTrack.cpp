#include "NozzleTrack.hpp"

#include <algorithm>
#include <cstddef>

#include "../libslic3r.h"

namespace Slic3r {

static double segment_length(const Point3 &a, const Point3 &b) { return unscaled((b.to_point() - a.to_point()).cast<double>().norm()); }

NozzleTrack NozzleTrack::from_line_start(const ExtrusionPaths &paths, bool closed, coord_t flat_z)
{
    NozzleTrack track;
    if (paths.empty())
        return track;
    track.append(paths, closed, flat_z);
    if (track.m_points.empty())
        return track;
    const ExtrusionPath &first = paths.front();
    const coord_t        start_z = first.z_contoured ? first.polyline.points.front().z() : flat_z;
    for (Point3 &point : track.m_points)
        point.z() -= start_z;
    if (closed)
        track.start_at(first.first_point());
    return track;
}

void NozzleTrack::append(const ExtrusionPaths &paths, bool reverse, coord_t flat_z)
{
    for (size_t i = 0; i < paths.size(); ++i) {
        const ExtrusionPath &path = paths[reverse ? paths.size() - 1 - i : i];
        if (path.is_force_no_extrusion() || path.mm3_per_mm <= 0.)
            return;
        Points3 points = path.polyline.points;
        if (points.empty())
            continue;
        if (reverse)
            std::reverse(points.begin(), points.end());
        if (!m_points.empty() && segment_length(m_points.back(), points.front()) > 0.5 * path.width)
            return;
        for (Point3 &point : points) {
            if (!path.z_contoured)
                point.z() = flat_z;
            if (m_points.empty() || m_points.back() != point)
                m_points.push_back(point);
        }
    }
}

double NozzleTrack::length() const
{
    double length = 0.;
    for (size_t i = 0; i + 1 < m_points.size(); ++i)
        length += segment_length(m_points[i], m_points[i + 1]);
    return length;
}

void NozzleTrack::turn_back()
{
    m_points.reserve(2 * m_points.size());
    for (size_t i = m_points.size(); i > 1; --i)
        m_points.push_back(m_points[i - 2]);
}

void NozzleTrack::start_at(const Point &point)
{
    if (m_points.empty())
        return;
    m_points.front().x() = point.x();
    m_points.front().y() = point.y();
}

// Ends the track at `t` of the given segment.
void NozzleTrack::cut(size_t segment, double t)
{
    const Point3 a = m_points[segment], b = m_points[segment + 1];
    m_points.resize(segment + 1);
    const Point3 end(Vec3d(a.cast<double>() + std::clamp(t, 0., 1.) * (b - a).cast<double>()).array().round().matrix().cast<coord_t>());
    if (end != a)
        m_points.push_back(end);
}

void NozzleTrack::clip(double length)
{
    for (size_t i = 0; i + 1 < m_points.size(); ++i) {
        const double segment = segment_length(m_points[i], m_points[i + 1]);
        if (segment >= length) {
            this->cut(i, segment > 0. ? length / segment : 0.);
            return;
        }
        length -= segment;
    }
}

void NozzleTrack::clip_below_line(double level, double slope)
{
    // Rounding of heights that are the same.
    constexpr double tolerance = 0.005;
    double           position  = 0.;
    for (size_t i = 0; i + 1 < m_points.size(); ++i) {
        const double segment = segment_length(m_points[i], m_points[i + 1]);
        const double from_z = unscaled<double>(m_points[i].z()), to_z = unscaled<double>(m_points[i + 1].z());
        // The line is straight and the nozzle's path only bends up, so the line crosses it once.
        const auto   above = [&](double t) {
            return from_z + t * (to_z - from_z) > std::max(0., position + t * segment - level) * slope + tolerance;
        };
        if (above(1.)) {
            double lo = 0., hi = 1.;
            for (int step = 0; step < 30; ++step)
                (above(0.5 * (lo + hi)) ? hi : lo) = 0.5 * (lo + hi);
            this->cut(i, lo);
            return;
        }
        position += segment;
    }
}

} // namespace Slic3r
