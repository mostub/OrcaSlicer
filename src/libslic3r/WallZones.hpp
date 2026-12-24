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
#include <optional>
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

// How far each zone moves its walls, in mm, positive away from the material, 0 for the unpainted wall. Within the limits of the
// options, whatever a project stores.
WallZoneValues wall_zone_shifts(const PrintObjectConfig &config);

// The ramp at the border of a zone is this many times as long as the difference between the shifts on its two sides.
constexpr double wall_zone_ramp_ratio = 10.;

// A piece of a wall that runs without a corner: the zone it is painted with, its length in mm, and the shift it gets.
struct WallZonePiece
{
    size_t zone;
    double length;
    double shift{0.};
};

// Gives each piece the shift of its zone, with a ramp at each border between two zones. The ramp to the unpainted wall lies
// inside the paint, the one between two painted zones is centered on their border. In a closed wall the last piece borders on
// the first.
void ramp_wall_zone_shifts(std::vector<WallZonePiece> &wall, bool closed, const WallZoneValues &shifts);

// Which zone the walls of a layer belong to, by the outline of the layer before any X-Y compensation.
class WallZoneMap
{
public:
    explicit WallZoneMap(const std::vector<ColoredLines> &contours);

    // The zone of the outline nearest to the position, in unscaled coordinates of the object. A wall further in belongs to
    // the zone of the outline it follows.
    size_t zone_at(const Vec2d &position) const;

    // The share a wall line of this width prints at. A line between two faces, see docs/HLSD/wall-zones.md, takes the lower
    // share of the painted ones, any other line that of zone_at(). `side` is the unit vector across the line, `shifts` how
    // far the zones have moved their walls.
    double share_at(const Vec2d &position, const Vec2d &side, double width, const WallZoneValues &shares, const WallZoneValues &shifts) const;

    // The zone whose shift the wall at `face` gets, `outward` its unit normal. Where the wall is painted on both faces and
    // at most `shared_width` thick, before or after it moves, both faces get the smaller shift.
    size_t shift_zone_at(const Vec2d &face, const Vec2d &outward, double shared_width, const WallZoneValues &shifts) const;

private:
    struct Face
    {
        size_t zone;
        double distance; // Along the direction it is looked for in, negative behind the position.
    };
    // The nearest face within `reach` that faces along `side`, a unit vector, so there is no air before it. It may lie up to
    // `behind` on the other side of the position.
    std::optional<Face> face_toward(const Vec2d &position, const Vec2d &side, double reach, double behind) const;

    AABBTreeLines::LinesDistancer<Linef> m_outline;
    std::vector<uint8_t>                 m_zones; // By the lines of m_outline.
};

// The thickest wall whose two faces share a line, in mm: one line, or two outer lines more than half on top of each other.
// `line_width` is that of the outer wall, `outer_wall_overlap` a share. Arachne prints a single line up to `arachne_split_width`,
// empty for the classic walls.
double shared_wall_width(double line_width, double outer_wall_overlap, std::optional<double> arachne_split_width);

// The map of each layer of the object, nullptr for a layer without paint. Call it while the slices are not compensated yet.
std::vector<std::shared_ptr<const WallZoneMap>> wall_zone_maps(const PrintObject &print_object, const std::function<void()> &throw_on_cancel);

} // namespace Slic3r

#endif // slic3r_WallZones_hpp_
