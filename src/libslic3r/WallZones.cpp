#include "WallZones.hpp"

#include "Model.hpp"
#include "Print.hpp"
#include "PrintConfig.hpp"
#include "TriangleSelector.hpp"

#include <algorithm>
#include <utility>

namespace Slic3r {

WallZoneValues wall_zone_speeds(const PrintObjectConfig &config)
{
    auto share = [](const ConfigOptionPercent &percent) { return std::clamp(percent.value, 10., 300.) / 100.; };
    return {1., share(config.wall_zone_green_speed), share(config.wall_zone_blue_speed), share(config.wall_zone_red_speed)};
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
