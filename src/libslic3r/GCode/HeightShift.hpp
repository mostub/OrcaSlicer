#pragma once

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

    static constexpr double ramp_ratio = 20.;

    double ramp_height() const { return walls - overlap; }
    double ramp_length() const { return ramp_ratio * this->ramp_height(); }
};

// Raises the sections of a wall, given as its paths in print order (`closed` for a loop), whose centre line lies on a
// line in `printed` or on an earlier part of the wall itself, that is within half its width of it. A raised section is
// on the overlap level all along; its ramps lie outside it, the one up ending where it starts, the one down starting
// where it ends. Sections closer than two ramps merge. A wall shorter than two ramps stays on the wall level, an open
// wall without the room for a ramp before its first or after its last section starts or ends on the overlap level,
// and a loop raised all round is on it everywhere. Each point gets its Z relative to the layer height and the paths
// become z_contoured, with a point at each end of a ramp and at least every fifth of it. Returns false and leaves the
// paths alone when no section is raised: they then lie flat on the wall level.
bool raise_overlapping_sections(ExtrusionPaths &paths, bool closed, const HeightShift &shift, const Lines &printed);

// The paths of a wall for the extra round on top of an object's last layer, which fills the layer up to its height:
// flat at the layer height, each part with the share of its extrusion it lay below it, its depth over the layer
// height. Takes the paths as raise_overlapping_sections() left them: a flat path lay on the wall level, a z_contoured
// one at the Z of its points; it comes back in flat pieces of one share each.
ExtrusionPaths top_round_paths(const ExtrusionPaths &paths, const HeightShift &shift, double layer_height);

// Appends the centre lines of `paths` to `printed`.
void append_printed_lines(const ExtrusionPaths &paths, Lines &printed);

} // namespace Slic3r
