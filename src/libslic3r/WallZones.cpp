#include "WallZones.hpp"

#include "Model.hpp"
#include "OuterWallOverlap.hpp"
#include "Print.hpp"
#include "PrintConfig.hpp"
#include "TriangleSelector.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>
#include <utility>

namespace Slic3r {

WallZoneValues wall_zone_speeds(const PrintObjectConfig &config)
{
    auto share = [](const ConfigOptionPercent &percent) { return std::clamp(percent.value, 10., 300.) / 100.; };
    return {1., share(config.wall_zone_green_speed), share(config.wall_zone_blue_speed), share(config.wall_zone_red_speed)};
}

WallZoneValues wall_zone_shifts(const PrintObjectConfig &config)
{
    auto limited = [](const ConfigOptionFloat &value) { return std::clamp(value.value, -1., 1.); };
    return {0., limited(config.wall_zone_green_xy_compensation), limited(config.wall_zone_blue_xy_compensation),
            limited(config.wall_zone_red_xy_compensation)};
}

void ramp_wall_zone_shifts(std::vector<WallZonePiece> &wall, bool closed, const WallZoneValues &shifts)
{
    const size_t count = wall.size();
    // A closed wall is walked from a border on, so no run of one zone is split.
    size_t start      = 0;
    bool   has_border = !closed;
    for (size_t i = 0; closed && i < count && !has_border; ++i)
        if (wall[i].zone != wall[(i + count - 1) % count].zone) {
            start      = i;
            has_border = true;
        }
    auto at = [&](size_t i) -> WallZonePiece & { return wall[(start + i) % count]; };
    // The shift right at the border of two zones.
    auto at_border = [&shifts](size_t a, size_t b) { return a == 0 || b == 0 ? 0. : 0.5 * (shifts[a] + shifts[b]); };

    for (size_t begin = 0, end = 0; begin < count; begin = end) {
        double length = 0.;
        for (end = begin; end < count && at(end).zone == at(begin).zone; ++end)
            length += at(end).length;
        const size_t          zone   = at(begin).zone;
        const double          target = shifts[zone];
        std::optional<double> from, to; // The shifts at the two ends of the run, where a border is.
        if (has_border && (begin > 0 || closed))
            from = at_border(at(begin + count - 1).zone, zone);
        if (has_border && (end < count || closed))
            to = at_border(zone, at(end).zone);
        double position = 0.;
        for (size_t i = begin; i < end; ++i) {
            WallZonePiece &piece  = at(i);
            const double   before = position + 0.5 * piece.length, after = length - before;
            position += piece.length;
            if (from && to && std::abs(*to - *from) * wall_zone_ramp_ratio > length) {
                // Too short for a ramp of that ratio between its two neighbours.
                piece.shift = *from + (*to - *from) * before / length;
                continue;
            }
            piece.shift = target;
            if (from)
                piece.shift = std::clamp(piece.shift, *from - before / wall_zone_ramp_ratio, *from + before / wall_zone_ramp_ratio);
            if (to)
                piece.shift = std::clamp(piece.shift, *to - after / wall_zone_ramp_ratio, *to + after / wall_zone_ramp_ratio);
        }
    }
}

WallZoneMap::WallZoneMap(const std::vector<ColoredLines> &contours)
{
    Linesf lines;
    for (const ColoredLines &contour : contours)
        for (const ColoredLine &line : contour) {
            if (line.line.a == line.line.b)
                continue;
            lines.emplace_back(unscaled(line.line.a), unscaled(line.line.b));
            m_zones.emplace_back(uint8_t(line.color));
        }
    m_outline = AABBTreeLines::LinesDistancer<Linef>(std::move(lines));
}

size_t WallZoneMap::zone_at(const Vec2d &position) const
{
    if (m_zones.empty())
        return 0;
    const size_t line = std::get<1>(m_outline.distance_from_lines_extra<false>(position));
    return line < m_zones.size() ? m_zones[line] : 0;
}

std::optional<WallZoneMap::Face> WallZoneMap::face_toward(const Vec2d &position, const Vec2d &side, double reach, double behind) const
{
    std::optional<Face> nearest;
    double              nearest_distance = std::numeric_limits<double>::max();
    for (size_t idx : m_outline.all_lines_in_radius(position, std::sqrt(2.) * reach)) {
        const Linef &line  = m_outline.get_line(idx);
        const Vec2d  along = line.b - line.a;
        // Material lies to the left of the lines. A face turned by 60 degrees or more belongs to another wall.
        if (along.y() * side.x() - along.x() * side.y() <= 0.5 * along.norm())
            continue;
        const double t        = std::clamp((position - line.a).dot(along) / along.squaredNorm(), 0., 1.);
        const Vec2d  offset   = line.a + along * t - position;
        const double distance = offset.dot(side), aside = std::abs(offset.x() * side.y() - offset.y() * side.x());
        // At the corner of a thin wall the face beside it ends as far before the corner as the wall is thick.
        if (distance > reach || distance <= -behind || aside > std::abs(distance) + 0.01)
            continue;
        if (offset.norm() < nearest_distance) {
            nearest_distance = offset.norm();
            nearest          = Face{m_zones[idx], distance};
        }
    }
    return nearest;
}

namespace {

// Which of two painted zones moves a wall less. Of two opposite shifts it is the one into the material, so both faces of the
// wall choose the same.
size_t smaller_shift(size_t a, size_t b, const WallZoneValues &shifts)
{
    const double size_a = std::abs(shifts[a]), size_b = std::abs(shifts[b]);
    return size_a < size_b || (size_a == size_b && shifts[a] <= shifts[b]) ? a : b;
}

// Keeps a width drawn right at a limit on one side of it.
constexpr double width_tolerance = 0.02; // mm

} // namespace

double WallZoneMap::share_at(const Vec2d &position, const Vec2d &side, double width, const WallZoneValues &shares, const WallZoneValues &shifts) const
{
    if (m_zones.empty())
        return shares[0];
    double max_shift = 0.;
    for (double shift : shifts)
        max_shift = std::max(max_shift, std::abs(shift));
    const double half = 0.5 * width;
    const auto [nearest, nearest_idx, nearest_point] = m_outline.distance_from_lines_extra<false>(position);
    const double reach     = std::max(double(nearest), half) + half + 2. * max_shift;
    const Vec2d  wall      = (m_outline.get_line(nearest_idx).b - m_outline.get_line(nearest_idx).a).normalized();
    // At a corner a short piece of a line can run across the wall. There the nearest wall gives the direction.
    for (const Vec2d &across : {side, Vec2d(wall.y(), -wall.x())}) {
        const std::optional<Face> left = face_toward(position, across, reach, max_shift), right = face_toward(position, -across, reach, max_shift);
        if (!left || !right || (left->zone == 0 && right->zone == 0))
            continue;
        const bool   both        = left->zone != 0 && right->zone != 0;
        const size_t common      = both ? smaller_shift(left->zone, right->zone, shifts) : 0;
        const double left_moved  = left->distance + shifts[both ? common : left->zone];
        const double right_moved = right->distance + shifts[both ? common : right->zone];
        // The line is between the faces if the farther one is less than half a line width farther away than the other.
        if (std::min(left_moved, right_moved) > -width_tolerance &&
            std::max(left_moved, right_moved) < std::max(std::min(left_moved, right_moved), half) + half - width_tolerance)
            return both ? std::min(shares[left->zone], shares[right->zone]) : shares[left->zone != 0 ? left->zone : right->zone];
    }
    return shares[zone_at(position)];
}

size_t WallZoneMap::shift_zone_at(const Vec2d &face, const Vec2d &outward, double shared_width, const WallZoneValues &shifts) const
{
    const size_t own = zone_at(face);
    if (own == 0)
        return own;
    // A wall that moves into the material can be thicker before.
    const std::optional<Face> opposite = face_toward(face, -outward, shared_width + 2. * std::abs(shifts[own]), 0.);
    if (!opposite || opposite->zone == 0)
        return own;
    const size_t common = smaller_shift(own, opposite->zone, shifts);
    return opposite->distance + std::min(0., 2. * shifts[common]) <= shared_width ? common : own;
}

double shared_wall_width(double line_width, double outer_wall_overlap, std::optional<double> arachne_split_width)
{
    if (arachne_split_width)
        return *arachne_split_width;
    // Two outer lines are never closer than the overlap allows, see wall_cross_section().
    const bool on_top = outer_wall_spacing(line_width, line_width, outer_wall_overlap) < 0.5 * line_width - width_tolerance;
    return on_top ? 1.5 * line_width - width_tolerance : line_width + outer_wall_fit_tolerance;
}

std::vector<std::shared_ptr<const WallZoneMap>> wall_zone_maps(const PrintObject &print_object, const std::function<void()> &throw_on_cancel)
{
    const std::vector<std::vector<ColoredLines>> contours = painted_contours(
        print_object, [](const ModelVolume &mv) { return ModelVolumeFacetsInfo{mv.wall_zone_facets, mv.is_wall_zone_painted(), false}; },
        wall_zone_count, TriangleSelector::WallZoneMinTiltDeg, throw_on_cancel);
    std::vector<std::shared_ptr<const WallZoneMap>> maps(contours.size());
    for (size_t layer_id = 0; layer_id < contours.size(); ++layer_id)
        if (!contours[layer_id].empty())
            maps[layer_id] = std::make_shared<const WallZoneMap>(contours[layer_id]);
    return maps;
}

} // namespace Slic3r
