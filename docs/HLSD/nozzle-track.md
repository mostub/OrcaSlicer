# Lifting and lowering along the printed line

A Z hop of the type Slope rises at the traveling angle straight towards the destination of the travel. Seen from above that
often leads across the part, next to the line just printed. With `z_hop_follow_path` ("Lift along the printed line") the nozzle
rises on the line itself and only then travels to its destination:

    wipe or moving retraction ── lift on the track ── distance to the next layer (vertical, at a layer change) ── travel

The lift is `z_hop / tan(travel_slope)` long. The option belongs to the process, is off by default and has an effect only for
the Z-hop type Slope. Auto, Normal and Spiral, a spiral vase, tool changes and the prime tower keep their lifts.

## The track

`NozzleTrack` is a printed line as a path for the nozzle, from one of its ends on. It is built from the extrusion paths as they
are printed, so it exists with wiping disabled too:

- Of a closed wall it goes over the start of the wall and on in the direction of print.
- Of any other line it goes back the way the nozzle came. A loop with parts left out is such a line.

These are the directions of the wipe, so the lift continues it; `Wipe::wipe()` takes the length it covers off the track.

The wipe, the lift, the descent and the approach never get shorter for want of track. Where a line is shorter than they need, the
nozzle stays on what is printed:

- An open line goes on over the line printed before it, backwards, if that line has the same height and ends within half a line
  width of its start (`NozzleTrack::continue_with()`). `GCode::m_printed_line` keeps that track behind the travel. A larger gap is
  not crossed, as the way over it would lie off the lines.
- What is still missing, `NozzleTrack::extend()` adds: once more around a closed wall, back and forth on any other line.

The track ends at a gap within a line, at a path that does not extrude, and where a wall with height shift rises faster than the
nozzle does; it is extended from there too. A line shorter than 0.1 mm is no track to move back and forth on.

`GCode` keeps the track of the last line in `m_line_end`. A travel uses it up, whether it lifts or not, so a nozzle never follows a
line it has left. Only a travel to an extrusion path lifts along it, and a moving Beckhoff retraction behind the last line of the print
or of an object, which no such travel follows.

## The lift

`GCode::lift_along_line()` cuts the track to the length of the lift, and `GCodeWriter::lift_along()` writes it. The travel is planned
from the end of the lift afterwards, including crossing walls and exclusion volumes.

Without a track the lift stays pending in the writer. `travel_to_xyz()` then makes it as it makes every slope lift: at the same
angle straight towards the destination, or spread over a travel that is too short for that.

At a layer change the lift starts at the height of the previous layer and the distance between the layers follows vertically, once
the whole hop is made.

## Speed

A flat angle turns a low Z speed into a high XY speed, so two limits hold for a lift that follows the line, its part in the travel
and the vertical move at a layer change:

    F = min(Z limit / sin(angle), outer wall speed / cos(angle))

The Z limit is the machine limit `machine_max_speed_z` in normal mode, or `travel_speed_z` where that is set and lower. It holds for
Beckhoffcode too, although the file does not state it. In XY the speed is that of `outer_wall_speed`, and on the first layer not more
than `initial_layer_speed`. The travel speed remains the upper limit. `GCodeWriter::set_slope_speed_limits()` applies them; other
lifts have no such limit.

## Lowering

With `z_lower_follow_path` ("Lower along the printed line") the nozzle comes down the same way, mirrored: along the line it prints
next, at the traveling angle, to the start of that line. Without it the nozzle comes down vertically at the start. The two options
are independent of each other.

    travel ── descent on the track ── [approach at line height] ── line

The track is the one of the approach of a moving Beckhoff unretraction ([beckhoff-retraction.md](beckhoff-retraction.md)): the end
of a closed wall, which is not printed yet, or the line itself. `GCode::set_line_start()` builds it before the line and
`travel_to()` uses it. The descent ends where that unretraction begins, and at the start of the line without one. The nozzle does not dip into the line: the track ends where the line rises above the descent.

The travel keeps the height of the lift up to the descent. Without a track the descent comes off the last straight part of the
travel, at the same angle. If that part is too short, the nozzle goes down vertically by the rest first.
`GCodeWriter::lower_along()` writes the descent, with the speed limits of the lift.
