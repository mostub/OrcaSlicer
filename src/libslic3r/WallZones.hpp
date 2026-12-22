#ifndef slic3r_WallZones_hpp_
#define slic3r_WallZones_hpp_

#include "AABBTreeLines.hpp"
#include "Line.hpp"
#include "MultiMaterialSegmentation.hpp"
#include "Point.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <vector>

namespace Slic3r {

class PrintObject;
class PrintObjectConfig;

// 3DKG: The wall zones painted green, blue and red, see docs/HLSD/wall-zones.md. A zone is given by the number of its state:
// 0 for the unpainted wall, 1 green, 2 blue, 3 red.
constexpr size_t wall_zone_count = 4;
using WallZoneValues             = std::array<double, wall_zone_count>;

// The share of its speed each zone prints at, 1 for the unpainted wall. Within the limits of the options, whatever a project stores.
WallZoneValues wall_zone_speeds(const PrintObjectConfig &config);

// Which zone the walls of a layer belong to, by the outline of the layer before any X-Y compensation.
class WallZoneMap
{
public:
    explicit WallZoneMap(const std::vector<ColoredLines> &contours);

    // The zone of the outline nearest to the position, in unscaled coordinates of the object. A wall further in belongs to
    // the zone of the outline it follows.
    size_t zone_at(const Vec2d &position) const;

private:
    AABBTreeLines::LinesDistancer<Linef> m_outline;
    std::vector<uint8_t>                 m_zones; // By the lines of m_outline.
};

// The map of each layer of the object, nullptr for a layer without paint. Call it while the slices are not compensated yet.
std::vector<std::shared_ptr<const WallZoneMap>> wall_zone_maps(const PrintObject &print_object, const std::function<void()> &throw_on_cancel);

} // namespace Slic3r

#endif // slic3r_WallZones_hpp_
