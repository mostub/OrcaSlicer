#pragma once

#include "../ExtrusionEntity.hpp"
#include "../Point.hpp"
#include "../Polyline.hpp"

namespace Slic3r {

// A printed line as a path for the nozzle while it does not extrude, see docs/HLSD/nozzle-track.md.
//
// It leads away from one end of the line, on the line itself. X and Y are those of the paths; Z is the height of the line above
// that end. It ends where the line has a gap or does not extrude, unless extend() leads it on.
class NozzleTrack
{
public:
    NozzleTrack() = default;
    // A level track.
    explicit NozzleTrack(const Polyline &path);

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
    // Goes on over the line printed right before, whose track starts at most `max_gap` mm from where this one ends.
    void continue_with(const NozzleTrack &previous, double max_gap = 0.);
    // Comes over the line in front of it: `ahead` leads away from the same point, back over that line.
    void lead_in(const NozzleTrack &ahead);
    // How far the track stays at the height of its start, in mm.
    double level_length() const;
    // Leads from the nozzle to the first point.
    void start_at(const Point &point);
    // Makes the track at least `length` mm long without leaving the line: once more around a closed wall, else back and forth.
    // A track shorter than min_length stays as it is.
    void extend(double length);
    // Keeps the first `length` mm.
    void clip(double length);
    // Leaves out the first `length` mm.
    void advance(double length);
    // Ends the track where the line is higher than a nozzle that stays at the start's height for `level` mm and then rises by
    // `slope` mm per mm.
    void clip_below_line(double level, double slope);

    // A nozzle does not turn on a line shorter than this, in mm.
    static constexpr double min_length = 0.1;

private:
    void append(const ExtrusionPaths &paths, bool reverse, coord_t flat_z);
    void cut(size_t segment, double t);

    Points3 m_points;
};

} // namespace Slic3r
