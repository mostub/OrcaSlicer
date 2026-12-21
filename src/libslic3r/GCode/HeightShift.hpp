#pragma once

#include "libslic3r/ExPolygon.hpp"
#include "libslic3r/ExtrusionEntity.hpp"
#include "libslic3r/Line.hpp"

namespace Slic3r {

// 3DKG: the line groups of a layer at different heights (options height_shift_overlap and height_shift_walls). From
// the second layer on the walls lie `walls` below the layer height, the sections of a wall that run over a wall
// printed before them (the second line of an overlapping pair) lie `overlap` below it, and everything else stays at
// the layer height. A wall changes between the two levels on ramps of full height and 20 times its length, so it
// stays one line.
struct HeightShift
{
    double walls   = 0.; // mm below the layer height
    double overlap = 0.; // mm below the layer height, at most `walls`
    // How much a wall has to overlap a wall before it to rise, as a share of its width: 100% less the distance of
    // their centre lines over its width (height_shift_overlap_threshold). 0.5 has its centre line within half its width.
    double threshold = 0.5;

    static constexpr double ramp_ratio = 20.;

    double ramp_height() const { return walls - overlap; }
    double ramp_length() const { return ramp_ratio * this->ramp_height(); }
};

// Raises the sections of a wall, given as its paths in print order (`closed` for a loop), that overlap a line in
// `printed` or an earlier part of the wall itself by at least `threshold` of their width. A raised section is on the
// overlap level all along; its ramps lie outside it, the one up ending where it starts, the one down starting
// where it ends. Sections closer than two ramps merge. A wall shorter than two ramps stays on the wall level, an open
// wall without the room for a ramp before its first or after its last section starts or ends on the overlap level,
// and a loop raised all round is on it everywhere. Each point gets its Z relative to the layer height and the paths
// become z_contoured, with a point at each end of a ramp and at least every fifth of it. Returns false and leaves the
// paths alone when no section is raised: they then lie flat on the wall level.
bool raise_overlapping_sections(ExtrusionPaths &paths, bool closed, const HeightShift &shift, const Lines &printed);

// The paths of a wall for the extra round on a layer with a top surface, which fills the layer up to its height:
// flat at the layer height, each part with the share of its extrusion it lay below it, its depth over the layer
// height. Takes the paths as raise_overlapping_sections() left them: a flat path lay on the wall level, a z_contoured
// one at the Z of its points; it comes back in flat pieces of one share each.
ExtrusionPaths top_round_paths(const ExtrusionPaths &paths, const HeightShift &shift, double layer_height);

// The parts of `paths` inside `area`, in print order and direction. A part shorter than its width is left out.
ExtrusionPaths clip_paths(const ExtrusionPaths &paths, const ExPolygons &area);

// Appends the centre lines of `paths` to `printed`.
void append_printed_lines(const ExtrusionPaths &paths, Lines &printed);

} // namespace Slic3r
