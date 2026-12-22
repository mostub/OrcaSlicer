#include "WallZones.hpp"

#include "Model.hpp"
#include "Print.hpp"
#include "PrintConfig.hpp"
#include "TriangleSelector.hpp"

#include <algorithm>
#include <cmath>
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
