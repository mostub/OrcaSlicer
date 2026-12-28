#pragma once

#include "../ExtrusionEntity.hpp"
#include "../Point.hpp"

namespace Slic3r {

// A printed line as a path for the nozzle that does not extrude: the approach to its start, see docs/HLSD/beckhoff-retraction.md.
//
// The first point is where the line starts, and the path leads away from it on the line itself: backwards over the end of a
// closed wall, which is not printed yet, and otherwise over the line that follows. X and Y are those of the paths; Z is the
// height of the line above its start. It ends where the line has a gap or does not extrude.
class NozzleTrack
{
public:
    NozzleTrack() = default;

    // `flat_z` is the height of the paths without a height of their own (scaled), where others carry theirs.
    static NozzleTrack from_line_start(const ExtrusionPaths &paths, bool closed, coord_t flat_z = 0);

    bool           empty() const { return m_points.size() < 2; }
    const Points3 &points() const { return m_points; }
    double         length() const; // mm of XY
    Point          end() const { return m_points.back().to_point(); }

    // Moves the first point to where the nozzle is.
    void start_at(const Point &point);
    // Keeps the first `length` mm.
    void clip(double length);
    // Appends the way back to the first point.
    void turn_back();
    // Ends the track where the line is higher than a nozzle that stays at the start's height for `level` mm and then rises by
    // `slope` mm per mm.
    void clip_below_line(double level, double slope);

private:
    void append(const ExtrusionPaths &paths, bool reverse, coord_t flat_z);
    void cut(size_t segment, double t);

    Points3 m_points;
};

} // namespace Slic3r
