#pragma once

#include <algorithm>

namespace Slic3r {

// Overlap between the outer wall and the first inner wall (option outer_wall_overlap), as the share of the line width
// the two lines have in common: 0 puts them side by side, 1 on top of each other. The line width of a pair of
// different lines is their mean.

// Distance between the centerlines of the outer wall and the first inner wall.
inline double outer_wall_spacing(double ext_width, double width, double overlap)
{
    return 0.5 * (ext_width + width) * (1. - std::clamp(overlap, 0., 1.));
}

// Narrowest wall that still holds two lines of this width at this overlap, the width both lines span together.
inline double outer_wall_min_width(double width, double overlap)
{
    return width * (2. - std::clamp(overlap, 0., 1.));
}

// Values a legacy precise_outer_wall is loaded as. Off was the flow spacing, about 10 % for common line widths.
constexpr double outer_wall_overlap_precise_on  = 0.;
constexpr double outer_wall_overlap_precise_off = 10.;

} // namespace Slic3r
