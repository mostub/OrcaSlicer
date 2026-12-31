# Gap fill by thresholds

Three process options decide where classic walls get gap fill: `gap_fill_by_threshold` switches the rule on,
`gap_fill_from` and `gap_fill_to` are the smallest and the largest gap that gets it. Off is the default and leaves
the gap fill of `PerimeterGenerator::process_classic()` and the G-code as they were. All three are per region, so
an object may have its own.

The rule needs classic walls. A spiral vase ignores it, and so does everything `has_gap_fill` switches off, such as a
gap infill speed of 0. The gap fill inside solid surfaces (`gap_fill_target`) is another one and is not affected.

## The gap

The gap L is measured from edge to edge of two wall lines that face each other: the distance of their centre lines
less the width of a wall line. It is negative where the lines overlap. The thresholds are shares of B, the line
width of the sparse infill: with B = 2.5 mm, L = 2 mm is 80 % and an overlap of 0.5 mm is -20 %. The lower threshold
ends at -100 %, an overlap of a whole infill line.

| Gap | Result |
| --- | --- |
| L below `gap_fill_from` | nothing: no gap fill and no infill |
| in between | n = ceil(L / B) lines, at least one |
| L above `gap_fill_to` | infill, as in any wider area |

Exactly 100 % is one line, exactly 200 % two; 0.0125 mm of tolerance keep rounding from changing that. An upper
threshold below the lower one leaves no gap for gap fill, and `Print::validate()` says so.

## Lines

Each line has the width B and the flow of the sparse infill, whatever the size of the gap, times
`gap_fill_flow_ratio`. `initial_layer_line_width` does not count: B is the same on every layer. So a gap below 100 % gets more material than fits, more so the smaller it is; the tooltips
point to the flow ratio. The n lines share the gap evenly: their centre lines lie L / n apart and the outer ones
L / 2n from the edges of the walls. The lines have the role `erGapFill` and stay at the layer height when the height
shift lowers the walls.

A gap between a wall and a hole that has no line there is the exception, see [Narrow walls](narrow-walls.md): its line is
only as wide as the gap, and a gap too narrow for the ordinary gap fill stays empty.

## Finding the gaps

`GapFillByThreshold.cpp` takes the area inside the centre lines of the innermost walls. Its medial axis runs in the
middle between facing walls, and the width there is the distance of the centre lines. `process_classic()` asks for it
once per wall depth, for the part the next wall does not reach, and once for the area inside the last walls.

- The axis is cut where L passes a threshold or a multiple of B, so a wedge changes from empty to one line, to more
  lines and to infill at the right places.
- A piece shorter than B joins its neighbour. Between two pieces of the same kind it may be up to 1.2 times as long as
  the room is wide: the room is wider at a bend, and the line has to run through.
- A line shorter than `filter_out_gap_fill` is left out and its place goes to the infill.
- An axis that closes gives lines that run all around.
- Where a gap opens into a wide area its line ends there; where a wall runs across the gap, the line ends before it.

The gap is the one of the layer: elephant foot compensation makes the first layer's walls narrower and so its gaps
smaller, which may put them on the other side of a threshold.

The room of the gap fill and of the gaps below the lower threshold is taken from the infill areas after the infill
got its overlap with the walls, so no infill reaches into it. Only where a line ends beside infill does the infill
reach over its end by the infill/wall overlap, like it does over a wall.
