#ifndef slic3r_SlopeCompensation_hpp_
#define slic3r_SlopeCompensation_hpp_

#include "ExPolygon.hpp"
#include "WallLean.hpp"
#include "WallZones.hpp"

#include <array>

namespace Slic3r {

class PrintObjectConfig;

// 3DKG: What is added to the X-Y contour compensation by the slope of the wall, in mm, positive away from the material.
struct SlopeCompensation
{
    // The most a value moves a wall, whatever a project stores.
    static constexpr double limit = 1.;

    // Where the wall leans out by 25%, 100%, 175% and 250% of the layer height, and in by 25% and 100%.
    std::array<double, 4> outward{};
    std::array<double, 2> inward{};

    SlopeCompensation() = default;
    explicit SlopeCompensation(const PrintObjectConfig &config);

    bool   enabled() const;
    // The most any wall moves away from the material.
    double max_growth() const;
    // For a wall that leans inward by `lean`, a share of the layer height, or outward where it is negative: 0 within the
    // tolerance of a vertical wall, linear between the thresholds, and held past the last one.
    double at(double lean) const;
};

// Moves the walls of `outline`, the merged slices of a layer `layer_height` high, each by the compensation of its lean
// over the outline `below`, and by the shift of the wall zone it is painted with. The two faces of a wall up to `shared_width` thick share a
// shift, see WallZoneMap::shift_zone_at(). Without an outline below or without zones that
// part is left out. Returns `outline` itself where no wall moves.
ExPolygons compensate_slopes(const ExPolygons &outline, const WallLean::Outline &below, double layer_height, const SlopeCompensation &compensation,
                             const WallZoneMap *zones = nullptr, const WallZoneValues &shifts = {}, double shared_width = 0.);

} // namespace Slic3r

#endif // slic3r_SlopeCompensation_hpp_
