#ifndef slic3r_WallLean_hpp_
#define slic3r_WallLean_hpp_

#include "AABBTreeLines.hpp"
#include "Line.hpp"
#include "Point.hpp"

#include <cmath>

// 3DKG: How far a wall leans over the layer below, measured between the outlines of the two layers as a share of the
// height of the upper one. Whatever depends on the lean of a wall measures it here, so that it belongs to the same lean.
namespace Slic3r::WallLean {

// The outline of a layer, in unscaled coordinates at z = 0.
using Outline = AABBTreeLines::LinesDistancer<Linef3>;

// A wall counts as vertical while it leans out or in by at most this share of the layer height.
inline constexpr float vertical_tolerance = 0.05f;

// How far the outline `below` lies beyond `face`, a point of the outline of a layer `layer_height` high, straight out from
// the wall there: more than 0 where the wall leans inward, less than 0 where it sticks out past the layer below, and not
// finite without an outline below. `outward` is the unit normal of the wall, away from the material, or zero if unknown.
inline double inward_offset(const Outline &below, const Vec3d &face, const Vec3d &outward, float layer_height)
{
    double offset = -below.distance_from_lines<true>(face);
    if (std::isfinite(offset) && offset > vertical_tolerance * layer_height && !outward.isZero(0.)) {
        // The nearest edge below can belong to another face: step out until the outline below is reached. Nothing changes
        // past a lean of 1.
        constexpr int max_steps = 32;
        for (int step = 0; step < max_steps && offset < layer_height; ++step) {
            const double further = -below.distance_from_lines<true>(face + offset * outward);
            if (further < 0.001)
                break;
            offset += further;
        }
    }
    return offset;
}

// The value for a wall that leans inward by `lean`, a share of the layer height: `vertical` up to vertical_tolerance,
// blending linearly from there to `at_25` at 0.25 and on to `at_100` at 1, which holds further in.
inline float inward_value(float lean, float vertical, float at_25, float at_100)
{
    if (lean <= vertical_tolerance)
        return vertical;
    if (lean <= 0.25f)
        return vertical + (at_25 - vertical) * (lean - vertical_tolerance) / (0.25f - vertical_tolerance);
    if (lean <= 1.f)
        return at_25 + (at_100 - at_25) * (lean - 0.25f) / 0.75f;
    return at_100;
}

} // namespace Slic3r::WallLean

#endif // slic3r_WallLean_hpp_
