# Overhang distance

A printer that cannot bridge needs every layer to rest on the one below. "Limit overhang distance"
(`limit_overhang_distance`, off by default) lets a layer stick out by at most "Overhang distance"
(`overhang_distance`, 0.8 mm by default) and cuts off the rest, so the part differs from the model there. A flat
overhang becomes a slope of arctan(distance / layer height) from the vertical. Both options can be set per object.

## The rule

From the second layer up, by `OverhangDistance::limit()`:

> layer = slices of the layer ∩ (the layer below, as cut, grown by the distance)

- The distance is measured in XY only, so it does not depend on the layer height.
- Growing the layer below also shrinks its holes, so a hole closes by the distance per side and layer at most.
- All regions of a layer together carry the next one. Walls, infill and surfaces are generated from what is left.
- An island that lies on the layer below nowhere is dropped, even within the distance: it would hang in the air. So a
  part that starts in the air is not printed until the slope from the rest of the object reaches it.
- An island the cut leaves narrower than 0.1 mm everywhere is dropped. Thin islands of the model stay.
- An island that is not cut keeps its polygon unchanged, point for point.

The first layer with slices is never cut. The rule applies with supports too; they are generated for the cut shape. A
spiral vase, whole or in a height range, and a belt printer are left out.

## Arms that meet

Two arms that grow towards each other, as the two sides of a ring that starts in the air, touch with their round ends at
one point first. The connection there is narrower than a line and has a notch beside it, which the wall lines would
follow into the opening. `limit()` therefore takes the connection out again until the notch is no deeper than a tenth of
the width of the outer wall (`max_notch_depth`), so the arms close a layer or two later, all at once.

- The bottom of a notch is a corner into the material that growing two parts of the layer below makes. The parts must not
  be connected around it within two line widths. A notch of the model or a closing hole is no such place.
- A connection longer than two line widths (`max_neck_length`) has room for lines of its own and stays.
- Only material that does not lie on the layer below is taken out, so the limit holds and the arms never get shorter.
- Lines do not fill the corners of an outline. Arms measured by their lines (see [Finished lines](#finished-lines)) can
  therefore stop getting closer before the notch is filled, which would leave a gap up to the top. A connection that lies
  where the layer below had one taken out (`max_neck_overlap`) stays.

## Order

`PrintObject::limit_overhang_distance()` runs twice, each time from the bottom up in one thread, as every layer depends
on the cut one below:

1. In `slice_volumes()` after "Make overhangs printable", which adds material from the top down, and ahead of the wall
   zones, the color painting and all compensations. The compensation by slope and the overhang speeds therefore measure
   the cut shape.
2. In `slice()` after the X-Y, slope and elephant foot compensation and the polyholes. They move walls by different
   amounts from layer to layer, so only this pass guarantees the limit, and it wins over them.

The second pass measures from `Layer::lslices`, which leave out the elephant foot compensation on its layers: squeezed
onto the bed, those layers are as wide as without it. Layers left empty at the top are removed.

## Precision

The offset is round. The corners of its arcs lie on the circle and the chords inside, so the limit is not exceeded. The
polygon lies at most 0.005 mm inside the exact offset (`max_deviation`): the arc tolerance is 0.0015 mm, which the
rounded step count of Clipper2 can turn into 2.25 times as much, and thinning out adds up to 0.0015 mm. At 0.8 mm a
quarter circle has 13 chords.

Thinning out is needed because an offset turns every corner of an arc into two, which would double the points with each
layer. `thin_out()` only removes corners that point away from the material, so the polygon can only get smaller. The
"Resolution" that later simplifies the slices moves these arcs inward too.

## Finished lines

The cut outline is not what gets printed: a line rounds corners, leaves narrow places out, grows the model where it is too
narrow for its walls (`grow_for_walls()`, see [Narrow walls](narrow-walls.md)) and covers part of a hole it runs along. So
the finished lines are held to the limit as well:

> lines of the layer ⊆ (what the lines of the layer below cover, grown by the distance)

`limit_lines()` goes up the layers. What each layer covers and whether it reaches out of its room is worked out in parallel.
Only layers that do, or that rest on one that was changed, are made again one after the other. It runs twice:

1. **Walls**, `PrintObject::limit_wall_lines()` at the end of `make_perimeters()`. What the walls cover counts with the area
   inside them. A layer that reaches out gets its walls made again with its outline cut to what the walls below carry
   (`Layer::wall_outline`) and its growth cut to the room (`Layer::wall_growth_room`). What still reaches out is cut off the
   lines (`Layer::cut_lines_to()`).
2. **Fill**, `PrintObject::limit_fill_lines()` after the infill. Here the fill counts by its lines, sparse infill as closed
   as far as its lines are apart. Lines are only cut, not made again. Where neither the layer nor the one below was limited,
   the fill is that of any other part and stays as it is.

The next layer is measured from the outer walls and what is inside them, so with the classic wall generator only those are
made one after the other (`Layer::outer_walls_only`). The inner walls and the fill areas follow in parallel.

A line is cut where it reaches out of the room by more than `line_tolerance`. Pieces shorter than `min_line_length` widths are
dropped, as they would only leave a blob.

### The contour at a narrow place

The line of a contour that runs through beside a hole (see [Narrow walls](narrow-walls.md)) covers part of the hole. This is
decided for each hole: where the line would reach too far over the layer below, that hole keeps a closed line of its own, and
the line still runs through at the others.

### Hollows inside the walls

The fill inside the walls can start above an empty space, for example where a foot too narrow for fill widens. A line wider
than the space then reaches out by more than the distance and is cut, in this layer and in every one above it. Where such a
hollow has not got smaller over a height of half a line width, the line is let through: closed walls surround the hollow and
carry both of its ends. This is the one place where a line reaches out further than the distance. Lower hollows are left to
close by themselves.

### Short arms

An arm narrower than a line gets a single line along its middle. Normally one shorter than two line widths is left out, so
the arms of a cut layer would miss their first layers and appear all at once, over nothing. In limited layers
`middle_lines_of_arms()` lays it however short it is:

- It takes the middle of the arm around the missing piece. The medial axis of a short piece alone has branches to the
  corners as long as the middle, which would be printed across the arm.
- `middle_lines()` drops those branches but never a piece between two forks. A gap there would stay for good, as the next
  layer has nothing to rest on.
- The line ends where the arm has its full width, not at its tip or in a corner of it, and keeps to the room. Two arms that
  meet stay apart until the line can pass between them.

What still has no line then, such as an island on a corner of the layer below, gets one from `missing_lines()`, the
shortest there is if need be. Without it the layers above would start in the air. Of the places the room leaves for it,
`shortest_line()` takes the one where it reaches out of the model least.

## What the rule does not cover

- With Arachne walls, lines are only cut. Short arms get no lines of their own.
- A line counts from its start to its end. An extruder that is switched off ahead of the end, as with a negative
  `beckhoff_retract_offset`, leaves that piece to what still oozes out.
- With a distance above half the width of the outer wall, the middle of that wall leaves the layer below, and it is
  printed as an overhang wall.

## Messages

- If at least 0.05 mm³ were cut off, a slicing warning of the object names the volume and its share of the sliced volume.
  It counts the slices, not the lines.
- A second warning names how many lines were left out or lost more than their width in length, and in which layers.
