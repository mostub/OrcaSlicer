#ifndef slic3r_GapFillByThreshold_hpp_
#define slic3r_GapFillByThreshold_hpp_

#include "ExPolygon.hpp"
#include "Polygon.hpp"
#include "Polyline.hpp"

namespace Slic3r {

// 3DKG: the gap fill between classic walls by two thresholds (options gap_fill_by_threshold, gap_fill_from and
// gap_fill_to), see docs/HLSD/gap-fill-thresholds.md. Lengths are scaled.
struct GapFillThresholds
{
    double wall_width; // width of the wall lines on both sides
    double line_width; // width of the gap fill lines, that of the sparse infill
    double from;       // smallest gap that gets gap fill, from edge to edge of the wall lines, below 0 where they overlap
    double to;         // largest gap that gets gap fill
    double min_length; // a shorter gap fill line is left to the infill
    double overlap;    // how far the infill reaches over the end of a gap fill line, as it does over the walls
};

// How many lines a gap gets: 0 below the lower threshold, -1 above the upper one, where the infill goes.
int gap_fill_line_count(double gap, const GapFillThresholds &thresholds);

struct GapFillByThreshold
{
    Polylines lines;   // centre lines of the gap fill, one that ends where it starts runs around
    Polygons  covered; // the room of the gap fill and of the gaps too small for it, which gets no infill
};

// Appends the gap fill of `region`, the area inside the centre lines of the innermost walls. Only the parts outside
// `walls_inside` count, which the next walls fill.
void gap_fill_by_threshold(const ExPolygons &region, const Polygons &walls_inside, const GapFillThresholds &thresholds,
                           GapFillByThreshold &out);

} // namespace Slic3r

#endif // slic3r_GapFillByThreshold_hpp_
