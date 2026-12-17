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

// How much narrower than its lines need a wall may be and still count as holding them, in mm. Walls drawn to a
// multiple of the line width lie on the border between two cross-sections; their outline, rounded to polygons, must
// not tip the choice from one place to the next.
constexpr double outer_wall_fit_tolerance = 0.01;

// Distances between the centerlines of the classic walls.
struct WallSpacings
{
    double ext_width;       // width of the outer wall line
    double outer_outer;     // two outer walls facing each other across a thin wall
    double outer_inner;     // the outer wall and the first inner wall
    double inner;           // two inner walls
    double tolerance = 0.;  // a wall this much narrower than its lines need still holds them, see outer_wall_fit_tolerance
};

// Cross-section of a wall the model makes `model_width` wide, with `loops` walls on each side. Where it is too narrow
// for its lines they are moved outwards, the wall grows to `width`, so the lines keep their spacing:
// - narrower than one outer line: one line in the middle, the wall keeps its width (the line is wider);
// - room for the two outer lines only with a shift: both move outwards by half the shortfall;
// - room for a single inner line in the middle: the lines beside it move outwards by half the shortfall each;
// - room for two inner lines only with a shift: both move outwards by half the shortfall, and with them the lines
//   further out, so each keeps its distance to the next.
// A line is added where its shell has more than its own spacing of room, measured on the model, so a shift never
// makes room for another line. A wall on the border between two cross-sections, up to the tolerance past it, gets
// the one with fewer lines: three lines side by side fit a wall three lines wide.
struct WallCrossSection
{
    double width; // width the lines need, at least the model width
    int    lines; // lines across
};

inline WallCrossSection wall_cross_section(double model_width, int loops, const WallSpacings &s)
{
    if (model_width <= s.ext_width + s.tolerance)
        return { model_width, 1 };
    WallCrossSection out{ std::max(model_width, s.ext_width + s.outer_outer), 2 };
    double position = 0.5 * s.ext_width; // centerline of the last shell, from the model surface
    for (int shell = 1; shell < loops; ++ shell) {
        const double spacing = shell == 1 ? s.outer_inner : s.inner;
        const double room    = model_width - 2. * position; // between the two lines of the last shell
        if (room <= spacing + s.tolerance)
            break; // the lines of the last shell touch the middle line's place, as two outer walls without a gap do
        if (room <= 2. * spacing + s.tolerance) {
            // One line in the middle, at its spacing from the lines on both sides.
            out.width = std::max(out.width, 2. * (position + spacing));
            ++ out.lines;
            break;
        }
        position += spacing;
        out.width = std::max(out.width, 2. * position + s.inner);
        out.lines += 2;
    }
    return out;
}

// Values a legacy precise_outer_wall is loaded as. Off was the flow spacing, about 10 % for common line widths.
constexpr double outer_wall_overlap_precise_on  = 0.;
constexpr double outer_wall_overlap_precise_off = 10.;

} // namespace Slic3r
