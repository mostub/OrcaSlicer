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
// A connection that lies by more than this share where the layer below had one taken out stays: the arms do not get closer.
constexpr double max_neck_overlap = 0.8;
// A line may reach this much further than the distance, in mm, before it is cut: the rounding of the walls.
constexpr double line_tolerance = 0.012;
// What is left of a cut line is dropped if it is no longer than this many line widths.
constexpr double min_line_length = 0.2;

// `below` grown by `distance` mm, its corners rounded. The corners of the arcs lie on the circle, so nothing of the result
// lies further out than `distance`.
ExPolygons grow(const ExPolygons &below, double distance);

// The part of `outline`, the merged slices of a layer, that may be printed over `below`: at most `distance` mm away from it.
// Islands that do not lie on `below` anywhere are dropped, as are those the cut leaves too narrow. An island that is not
// cut is returned as it is. Where two arms grow towards each other they stay apart until the notch between them is nearly
// filled, so that no line of `line_width` mm has to follow it; 0 lets them meet at once.
ExPolygons limit(const ExPolygons &outline, const ExPolygons &below, double distance, double line_width = 0.);
// The same where `allowed`, what grow() gives for `below`, is known. `necks_found` gets the connections between two arms with a
// notch beside them, `necks_below` are those of the layer below. Lines do not fill the corners of an outline, so arms measured
// by them can stop getting closer before the notch is filled.
ExPolygons limit(const ExPolygons &outline, const ExPolygons &below, const ExPolygons &allowed, double distance, double line_width,
                 const ExPolygons &necks_below = {}, ExPolygons *necks_found = nullptr);

// Whether more of `lines`, what the lines of a layer cover, lies outside of `room` than `tolerance` mm.
bool exceeds(const ExPolygons &lines, const ExPolygons &room, double tolerance = line_tolerance);

// Cuts the slices of one region to the limited outline of its layer. An expolygon that is not cut is returned as it is.
ExPolygons clip(const ExPolygons &slices, const ExPolygons &limited_outline);

} // namespace OverhangDistance
} // namespace Slic3r

#endif // slic3r_OverhangDistance_hpp_
