# Overhang speed — High Level Design

Walls that stick out past the layer below print slower, so the plastic has time to set where little or nothing
holds it from underneath. The settings are in the process settings, page Speed, group "Overhang speed".

## Thresholds of walls

A wall's overhang is how far the outer edge of its line sticks out past the outline of the layer below, measured
against the height of the layer being printed. The four speeds apply at 25 %, 100 %, 175 % and 250 % of the layer
height (`overhang_1_4_speed` … `overhang_4_4_speed`, labelled with those shares). From the wall speed at no overhang
the speed blends linearly to each speed in turn, and the fourth speed holds past 250 %. A share above 100 % is a wall
leaning out further than 45 degrees, which a measure in line widths could not tell apart once the line no longer
touches the layer below.

`GCode::_extrude()` turns the shares into overlaps of the path width (`100 · (1 − share · layer height / width)`,
negative past the width) and passes them, with one level fewer than speeds, to
`ExtrusionQualityEstimator::estimate_extrusion_quality()` in `GCode/ExtrusionProcessor.hpp`. That function measures
the signed distance of each path point to the outline (`lslices`) of the layer below, adds points where the speed
changes along the path and gives each piece of the path the lower speed of its two ends.

Bridges keep thresholds in shares of the line width (10 %, 25 %, 50 %, 75 %, blending into the bridge speed at
100 %).

`overhang_threshold_reference` once chose between the line width and the layer height for walls. It is still
defined so that projects and profiles that store it load without a message, but `handle_legacy()` reads every
stored value as `layer_height`, it is not shown in the settings, and the G-code generator does not read it.

## Walls leaning inward

A wall whose layer lies inside the layer below leans inward. Its lean is the lateral offset of the outline of this
layer against the outline of the layer below, as a share of the layer height: the same measure as an overhang, in the
other direction. Two speeds, "25% inward" and "100% inward" (`overhang_inward_25_speed`, `overhang_inward_100_speed`,
in mm/s or a percentage of the wall speed), set the speed at a lean of 25 % and 100 % (45 degrees). From the wall speed
of a vertical wall the speed blends linearly to the first and then to the second, which holds further in, so a step
in from a wider layer below prints at the "100% inward" speed. They apply to outer and inner walls, with overhang
speed on; bridges are not affected.

The lean is measured by `ExtrusionQualityEstimator::slow_down_inward_lean()` in `GCode/ExtrusionProcessor.hpp`, which
`GCode::_extrude()` calls right after `estimate_extrusion_quality()` for each wall path. At a position it takes the
signed distance to the outline of the layer being printed less the signed distance to the outline of the layer below. The overhang measure, the distance from the outer edge of the line to the layer below, only sees the
unsupported side and reads differently for each wall loop; the difference of the two outlines reads 0 for a vertical
wall wherever the line lies in it, the inward offset where the layer lies inside the layer below, and less than 0 where
the wall sticks out, which is left to the overhang speeds. The tree of the current layer's outline is built the first
time a wall of the layer asks for it.

Each piece of the path between two of its points is measured inside it, at its middle and about every 2 mm along a
longer one, and prints at the lowest inward speed found there, capped at the speed the path prints at, or at its
overhang speed if that is lower. The ends of a piece are not measured: at a corner of the wall the nearest edge of both
outlines can be the other side of the corner, so a corner reads the lean of the side beyond it, and the piece on that
side would pass its speed on. At no lean both are the wall speed, so the speed runs on without a step from inward to outward. The
overlap that switches the overhang fan is not changed.

At their defaults, 100 % of the wall speed (0 also keeps the wall speed), the lean is not measured and the G-code is
the same as without the two settings. Only speeds change: the points of the path, their height (including a height
shift) and the moves written for them stay the same, so exports that allow only G1 moves are not affected.

## Slow down for curled perimeters

With "Slow down for curled perimeters" on, a wall over curled lines of the layer below gets an artificial overhang
distance from those lines, and its speed is the lower of that and the speed of its real overhang. The inward lean is
applied after it and only lowers a speed further, so the slowdown for curled perimeters works as it does without it.

## Tests

`tests/fff_print/test_extrusion_processor.cpp` checks the speeds at and between the thresholds, the inward speeds at
and between 25 % and 100 % and beyond, that vertical walls and overhangs keep their speeds, and a wedge whose face
leans in at 45 degrees; `tests/libslic3r/test_config.cpp` checks that a stored `line_width` loads as `layer_height`.
