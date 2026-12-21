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

## Slow down for curled perimeters

With "Slow down for curled perimeters" on, a wall over curled lines of the layer below gets an artificial overhang
distance from those lines, and its speed is the lower of that and the speed of its real overhang.

## Tests

`tests/fff_print/test_extrusion_processor.cpp` checks the speeds at and between the thresholds, and
`tests/libslic3r/test_config.cpp` that a stored `line_width` loads as `layer_height`.
