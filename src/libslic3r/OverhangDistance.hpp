#ifndef slic3r_OverhangDistance_hpp_
#define slic3r_OverhangDistance_hpp_

#include "ExPolygon.hpp"

namespace Slic3r {

// 3DKG: Limits how far a layer sticks out over the layer below, see docs/HLSD/overhang-distance.md.
namespace OverhangDistance {

// How far the polygon the layer may reach lies inside the exact round offset of the layer below, in mm, at most.
constexpr double max_deviation = 0.005;
// An island left by the cut is dropped where it is narrower than this everywhere, in mm.
constexpr double min_island_width = 0.1;
// Two parts of a layer that meet stay apart as long as the notch between them is deeper than this share of the line width.
constexpr double max_notch_depth = 0.1;
// A connection between them longer than this many line widths has room for lines of its own and stays.
constexpr double max_neck_length = 2.;

// `below` grown by `distance` mm, its corners rounded. The corners of the arcs lie on the circle, so nothing of the result
// lies further out than `distance`.
ExPolygons grow(const ExPolygons &below, double distance);

// The part of `outline`, the merged slices of a layer, that may be printed over `below`: at most `distance` mm away from it.
// Islands that do not lie on `below` anywhere are dropped, as are those the cut leaves too narrow. An island that is not
// cut is returned as it is. Where two arms grow towards each other they stay apart until the notch between them is nearly
// filled, so that no line of `line_width` mm has to follow it; 0 lets them meet at once.
ExPolygons limit(const ExPolygons &outline, const ExPolygons &below, double distance, double line_width = 0.);

// The part of `outline`, what the walls of a layer are laid in, whose lines reach at most `distance` over those of the layer
// below, which were laid in `below`. A line rounds the corners of its outline, so along the slanted end of an arm it moves on
// further than the outline does. Only cuts parts narrower than two lines and what is next to `held_back`, the part of the
// layer below that was cut off here.
ExPolygons limit_line_ends(const ExPolygons &outline, const ExPolygons &below, const ExPolygons &held_back, double distance, double line_width);

// Whether more of `lines`, what the walls cover outside of the slices, lies outside of `room` than the rounding of the offsets.
bool exceeds(const ExPolygons &lines, const ExPolygons &room);

// Cuts the slices of one region to the limited outline of its layer. An expolygon that is not cut is returned as it is.
ExPolygons clip(const ExPolygons &slices, const ExPolygons &limited_outline);

} // namespace OverhangDistance
} // namespace Slic3r

#endif // slic3r_OverhangDistance_hpp_
