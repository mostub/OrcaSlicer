# Lifting along the printed line

A Z hop of the type Slope rises at the traveling angle straight towards the destination of the travel. Seen from above that
often leads across the part, next to the line just printed. With `z_hop_follow_path` ("Lift along the printed line") the nozzle
rises on the line itself and only then travels to its destination:

    wipe or moving retraction ── lift on the track ── distance to the next layer (vertical, at a layer change) ── travel

The lift is `z_hop / tan(travel_slope)` long. The option belongs to the process, is off by default and has an effect only for
the Z-hop type Slope. Auto, Normal and Spiral, a spiral vase, tool changes and the prime tower keep their lifts.

## The track

`NozzleTrack` is a printed line as a path for the nozzle, from one of its ends on. It is built from the extrusion paths as they
are printed, so it exists with wiping disabled too:

- Of a closed wall it goes over the start of the wall and on in the direction of print, once around at most.
- Of any other line it goes back the way the nozzle came, and on over a piece of the line printed right before.

These are the directions of the wipe, so the lift continues it; `Wipe::wipe()` takes the length it covers off the track. The track
ends at a gap between two paths, at a path that does not extrude, and where a wall with height shift rises faster than the
nozzle does. A loop with parts left out has no track.

`GCode` keeps the track of the last line in `m_line_end`. A travel uses it up, whether it lifts or not, so a nozzle never follows a
line it has left. Only a travel to an extrusion path lifts along it.

## The lift

`GCode::lift_along_line()` cuts the track to the length of the lift, and `GCodeWriter::lift_along()` writes it. The travel is planned
from the end of the lift afterwards, including crossing walls and exclusion volumes.

Where the track is too short, the rest of the lift stays pending in the writer. `travel_to_xyz()` then makes it as it makes every
slope lift: at the same angle straight towards the destination, or spread over a travel that is too short for that. Without a
track all of the lift is made so.

At a layer change the lift starts at the height of the previous layer and the distance between the layers follows vertically, once
the whole hop is made.
