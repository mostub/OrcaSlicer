# Height shift of the line groups

Two process options print the lines of a layer at different heights: `height_shift_overlap` (A) and
`height_shift_walls` (B), both a share of the layer height. From the second layer on:

- the infill, top and bottom surfaces and everything else that is not a wall stay at the layer height;
- the sections of a wall that run over a wall printed before them lie A below it (the overlap level);
- the rest of the walls lie A + B below it (the wall level).

A + B is held to 90 % of the layer height, both shrinking alike, so a wall stays above the layer below. Both 0
switch the shift off and leave the G-code as it was; that is their default, so projects and profiles without
the options print unchanged. The first layer, a spiral vase and a belt printer are never shifted.

## Order

While a layer is shifted all its walls are printed before its infill, whatever `is_infill_first` says and
including the walls `print_after_infill` holds back: a wall after the infill would have the nozzle come down
through it. `GCode::extrude_perimeters()` decides this per region and sets the shift of the walls it prints.

## Levels and ramps

`GCode::_extrude_piece()` lowers a wall path by the wall level. A wall that has raised sections instead carries
its own Z per point, relative to the layer height, as a `z_contoured` path; its extrusion is not scaled by the Z
change, unlike Z anti-aliasing. `GCode/HeightShift.cpp` finds the sections and builds the ramps:

- A section is raised where the wall overlaps a wall the pass printed before it, or an earlier part of the wall
  itself, by at least `height_shift_overlap_threshold` (t, default 50 %) of its width w. The overlap of two lines
  is 100 % less the distance of their centre lines over w: 0 % where they just touch, 100 % where they lie on
  each other. So the centre line has to lie within (1 - t) w of the other one; an earlier part of the wall itself
  counts from 2 (1 - t) w and at least w behind it along the wall, so a corner never meets itself. The pass keeps the
  centre lines of the walls it has printed; a gap fill neither rises nor counts.
- A raised section is on the overlap level all along. The ramp up ends where it starts and the ramp down starts
  where it ends, so a ramp always runs over the wall level beside the overlap and never into it. A ramp is
  B high and 20 times as long, always in full.
- Sections closer than two ramps merge. A wall shorter than two ramps stays on the wall level. An open wall
  without room for a ramp before its first or after its last section starts or ends raised; a loop raised all
  round is raised everywhere.
- A ramp is written as up to five straight pieces of at least 0.1 mm. Walls with raised sections are never
  arc-fitted, so the G-code has no arc with a Z change.

A loop with a sloped seam sets its own Z and is not raised; it still counts as a wall under the walls after it.

## The top surfaces

Shifted walls leave the top of an object short by their depth, and so the edge of every top surface: the top of the
object, and a step or a slope further down. After the infill of a layer with a top surface, `GCode::extrude_top_round()`
prints its walls once more, flat at the layer height, each part with the share of its extrusion it lay below it:
A + B on the wall level, A on the overlap level, what lies between on a ramp (`top_round_paths()`). The infill already
lies at the layer height and is not printed again. The round writes no layer change, so it is part of the layer.

On an object's last layer the round runs along all its walls. On a layer below it, only along the walls that border a
top surface (a surface of type `stTop` in the region's slices, which keep it without a top shell too; the layers of
the top shell below it have none): `clip_paths()` keeps the
parts of a wall within the width of the region's walls of its top surfaces, the outer wall's and one inner wall's for
each wall loop, and outside the layer above shrunk by a quarter of the outer wall's width. A wall the layer above goes
on over keeps its depth, so the walls above it stand on it as on any other layer; a part shorter than its width is left
out. Such a loop is printed in parts, without a sloped seam. A layer without a top surface gets no round, and neither
does one without a height shift.

The layer change marker is written once per layer as before, so the preview, the layer count and the time
estimate see one layer; the Z moves inside it are ordinary moves.

## The height-shifted line type

The parts of a wall that run flat on the overlap level are written as their own line type, `erHeightShifted`
("Height-shifted line", red in the preview), so the preview shows them, can hide them, and gives their time and
material. Only the G-code type tag carries it: `_extrude_piece()` switches the tag where a raised wall reaches and
leaves the overlap level, inside one path, and the path keeps the role of its wall. Speeds, accelerations, flow,
cooling and every other setting that depends on the role are therefore those of the outer or inner wall the part
belongs to, and the G-code without the shift has no such type. The G-code processor takes a height-shifted line as
that wall where the role matters to it, for the seam marker and the line width; it adds no other behaviour. The ramps
and the walls on the wall level keep their own type, and so does the extra round on a top surface, which lies
flat at the layer height.

`erHeightShifted` comes after `erMixed` and `EGCodeExtrusionRole::HeightShifted` after `Mixed`, so the values of the
other roles stay as they were.
