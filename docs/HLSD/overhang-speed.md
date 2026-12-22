# Overhang speed — High Level Design

Walls that stick out past the layer below print slower, so the plastic has time to set where little or nothing
holds it from underneath. The settings are in the process settings, page Speed, group "Overhang speed".

## Thresholds of walls

A wall's overhang is how far the outline of the layer being printed lies beyond the outline (`lslices`) of the layer
below, measured against the height of the layer being printed. The four speeds apply at 25 %, 100 %, 175 % and 250 %
of the layer height (`overhang_1_4_speed` … `overhang_4_4_speed`, labelled with those shares), and the fourth speed
holds past 250 %. A share above 100 % is a wall leaning out further than 45 degrees, which a measure in line widths
could not tell apart once the line no longer touches the layer below.

`GCode::_extrude()` turns the shares into overlaps of the path width (`100 · (1 − share · layer height / width)`,
negative past the width) and passes them, with one level fewer than speeds, to
`ExtrusionQualityEstimator::estimate_extrusion_quality()` in `GCode/ExtrusionProcessor.hpp`. That function measures
each path point, adds points where the speed changes along the path and gives each piece of the path the lower speed
of its two ends.

### Measured between the outlines

Measured against the layer below alone, the overhang of a point is its signed distance to the outline below plus half
the path width: how far the outer edge of its line sticks out. An outer wall's line is wider than its spacing from the
next wall, so its edge reaches a little past the outline of its own layer, and a vertical outer wall reads a small
overhang on every layer. For walls, with overhang speed on, the estimator takes that reach off: it subtracts how far
the edge of the line lies past this layer's outline, which `estimate_points_properties()` applies to every distance it
measures through its `distance_correction` functor. The overhang of an outer wall is then the offset between the two
outlines, exactly 0 for a vertical wall whatever its line width. A wall further in, whose line does not reach its own
outline, has nothing taken off and keeps the overhang of its own line, which is less than that of the outlines.

With overhang speed on, the overhang fan reads the same overhang as the speeds, so a vertical wall whose line reaches
past its outline no longer switches it on. Where only the overhang fan needs the overhang, with overhang speed off,
the line itself is measured. Bridges are always measured against the layer below alone.

### Vertical tolerance

A wall counts as vertical while it leans out or in by at most 5 % of the layer height
(`WallLean::vertical_tolerance`, a fixed value, not a setting). Up to it the wall prints at the wall
speed. Past it the speed blends linearly from the wall speed, reaching each threshold's speed exactly at the threshold,
so it changes without a step at the tolerance as at every threshold. The tolerance absorbs the small offsets between
the outlines of layers that slicing a vertical face leaves, so a vertical wall is not broken into pieces of slightly
different speeds. Outward, the tolerance is the first overlap level `GCode::_extrude()` passes, at the wall speed;
inward, `WallLean::inward_value()` starts its blend there.

Bridges keep thresholds in shares of the line width (10 %, 25 %, 50 %, 75 %, blending into the bridge speed at
100 %).

`overhang_threshold_reference` once chose between the line width and the layer height for walls. It is still
defined so that projects and profiles that store it load without a message, but `handle_legacy()` reads every
stored value as `layer_height`, it is not shown in the settings, and the G-code generator does not read it.

## Walls leaning inward

A wall whose layer lies inside the layer below leans inward. Its lean is the offset of the outline of this layer
against the outline of the layer below, as a share of the layer height: the same measure as an overhang, in the other
direction. Two speeds, "25% inward" and "100% inward" (`overhang_inward_25_speed`, `overhang_inward_100_speed`, in mm/s
or a percentage of the wall speed), set the speed at a lean of 25 % and 100 % (45 degrees). From the wall speed at the
vertical tolerance the speed blends linearly to the first and then to the second, which holds further in, so a step in
from a wider layer below prints at the "100% inward" speed. They apply to outer and inner walls, with overhang speed
on; bridges are not affected.

The lean is measured by `ExtrusionQualityEstimator::apply_inward_lean()` in `GCode/ExtrusionProcessor.hpp`, which
`GCode::_extrude()` calls right after `estimate_extrusion_quality()` for each wall path. At a position it takes the
nearest point of the outline of the layer being printed, the face the wall stands on, and measures from there how far
out the outline of the layer below lies, straight out from the face: 0 for a vertical wall wherever the line lies in it,
the inward offset where the layer lies inside the layer below, and less than 0 where the wall sticks out, which is left
to the overhang speeds. Measured from the line itself, the outline below would be missed in thick layers, whose offset
per layer is large: the opposite face of a thin wall, or the face around a corner, is then nearer to the line. The tree
of the current layer's outline is built the first time a wall of the layer asks for it, and is shared with the outward
measure.

Each piece of the path between two of its points is measured inside it, at its middle and about every 2 mm along a
longer one, and takes the lowest inward speed found there. An inward speed below the wall speed only lowers the piece
further. One above the wall speed speeds the piece up, unless a curled edge slows the piece down, the path is held
below its wall speed (on the slow first layers, by resonance avoidance or in a scarf joint) or an overhang slows it
down. The overhang of the opposite face does not count: in a thin wall leaning to one side, the inner edge of the line
on the inward face can stick out past the layer below, but that overhang belongs to the line on the opposite face. It is
passed over where the line lies on the layer below up to its middle at least and does not reach the opposite face
itself. The ends of a piece are not measured: at a corner of the wall the nearest face can be the one beyond the corner,
and the piece on that side would pass its speed on. Within the tolerance on either side both
are the wall speed, so the speed runs on without a step from inward to outward. The overlap that switches the overhang
fan is not changed by the inward lean.

With a contour compensation by slope, both leans are measured between the outlines before the compensation
([slope-compensation.md](slope-compensation.md)).

At their defaults, 100 % of the wall speed (0 also keeps the wall speed), the lean is not measured. Only speeds
change: the points of the path, their height (including a height shift) and the moves written for them stay the
same, so exports that allow only G1 moves are not affected.

## Slow down for curled perimeters

With "Slow down for curled perimeters" on, a wall over curled lines of the layer below gets an artificial overhang
distance from those lines, and its speed is the lower of that and the speed of its real overhang; it blends from the
wall speed at the vertical tolerance like a real overhang. The inward lean is applied after it and never speeds up a
piece slowed down for curled lines.

## Tests

`tests/fff_print/test_extrusion_processor.cpp` checks the speeds at and between the thresholds, a vertical wall and
walls leaning out by 3 % and 10 % whose line reaches past its own outline, a wall further in that keeps the overhang of
its line, the inward speeds, below and above the wall speed, within the tolerance, at and between 25 % and 100 % and
beyond, on the inward face of a thin web in 2 mm layers and up to its ends, that a path held below its wall speed is not
sped up, that lines carrying the overhang of a leaning web stay slow, that vertical walls and overhangs keep their speeds
when the inward speeds are set, and a wedge whose face leans in at 45 degrees;
`tests/libslic3r/test_config.cpp` checks that a stored `line_width` loads as `layer_height`.
