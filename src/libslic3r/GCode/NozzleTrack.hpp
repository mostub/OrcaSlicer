#pragma once

#include "../ExtrusionEntity.hpp"
#include "../Point.hpp"

namespace Slic3r {

// A printed line as a path for the nozzle while it does not extrude, see docs/HLSD/nozzle-track.md.
//
// It leads away from one end of the line, on the line itself. X and Y are those of the paths; Z is the height of the line above
// that end. It ends where the line has a gap or does not extrude.
class NozzleTrack
{
public:
    NozzleTrack() = default;

    // Away from the start of a line that is not printed yet: backwards over the end of a closed wall, else over the line itself.
    // `flat_z` is the height of the paths without a height of their own (scaled), where others carry theirs.
    static NozzleTrack from_line_start(const ExtrusionPaths &paths, bool closed, coord_t flat_z = 0);
    // On from the end of a line that is printed: over the start of a closed wall, else back over the line.
    static NozzleTrack from_line_end(const ExtrusionPaths &paths, bool closed, coord_t flat_z = 0);

    bool           empty() const { return m_points.size() < 2; }
    const Points3 &points() const { return m_points; }
    double         length() const; // mm of XY
    Point          end() const { return m_points.back().to_point(); }

    void translate(const Point &by);
    // Goes on over the line printed right before, whose track starts where this one ends.
    void continue_with(const NozzleTrack &previous);
    // Moves the first point to where the nozzle is.
    void start_at(const Point &point);
    // Keeps the first `length` mm.
    void clip(double length);
    // Leaves out the first `length` mm.
    void advance(double length);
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
