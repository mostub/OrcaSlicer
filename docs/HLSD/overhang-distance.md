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

## Walls wider than the model

Where the model is too narrow for its wall lines, the classic wall generator grows it (`grow_for_walls()`, see
[Narrow walls](narrow-walls.md)), which would
reach over the limit at the end of an arm that is narrower than two lines. `PrintObject::limit_wall_growth()` therefore
follows the wall generation:

- It goes up the layers and keeps the outline each one is printed with, that is its slices and what they grew.
- A layer whose growth reaches further than the distance over that outline of the layer below gets its walls made once
  more, with the growth cut to it (`Layer::wall_growth_room`).

The same pass, with the classic wall generator, holds two more things to the limit:

- **Line ends.** A line rounds the corners of its outline. Along the slanted end of an arm it moves on further per layer
  than the outline does. In layers that were cut, `OverhangDistance::limit_line_ends()` compares what the lines cover with
  that of the layer below and cuts the outline of the walls (`Layer::wall_outline`), not the slices. Wider parts than two
  lines are left as they are, so where such an arm turns a corner its lines may reach further by up to half a line width.
- **The contour at a narrow place.** The line of a contour that runs through beside a hole (see
  [Narrow walls](narrow-walls.md)) covers part of the hole. Where that reaches too far over the layer below, the hole keeps
  its own rules.

The layers concerned are made again in parallel, so a part without narrow places costs next to nothing. Cut layers with
single lines are made one after the other from the bottom up: they are measured from what the walls below cover, not from
the slices, and so are the layers above until their lines have caught up.

## Short arms

An arm narrower than a line gets a single line along its middle. Normally one shorter than two line widths is left out, so
the arms of a cut layer would miss their first layers and appear all at once, over nothing. In cut layers
`middle_lines_of_arms()` lays it however short it is:

- It takes the middle of the arm around the missing piece. The medial axis of a short piece alone has branches to the
  corners as long as the middle, which would be printed across the arm.
- The line ends where the arm has its full width, not at its tip or in a corner of it, and keeps to what the layer below
  carries. Two arms that meet stay apart until the line can pass between them.

The lines of an arm may so end a line width or two before its slices. The volume the slicing reports as cut off counts
the slices, not this difference.

## What the rule does not cover

- With Arachne walls, the line ends and the short arms are not looked after.
- A neck narrower than a line may get no line at all, although the next layer rests on it. This happens where a part
  touches the one below by a corner only: the first layer or two of the slope stay unprinted there.
- A single line along a part narrower than itself keeps its width.
- With a distance above half the width of the outer wall, the middle of that wall leaves the layer below, and it is
  printed as an overhang wall.

## Message

If at least 0.05 mm³ were cut off, a slicing warning of the object names the volume and its share of the sliced volume.
