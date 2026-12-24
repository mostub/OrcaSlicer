# Painted Wall Zones

## Purpose

A wall zone is a part of an object's surface painted green, blue or red. Unpainted surface belongs to no zone.

## Data

| Member | Meaning |
| --- | --- |
| `ModelVolume::wall_zone_facets` | The painted facets of a model part. |
| `WALL_ZONE_GREEN`, `WALL_ZONE_BLUE`, `WALL_ZONE_RED` | The states 1, 2 and 3 of a facet (`EnforcerBlockerType`). |
| `is_wall_zone_painted()` | On `ModelVolume`, `ModelObject` and `PrintObject`: whether anything is painted. |

The paint takes the same way as the other painting of a part: undo and redo, copying, cutting, remapping onto a changed
mesh (`SavedPainting::wall_zones`) and the texture displacement bake.

`model_wall_zone_data_changed()` tells `Print::apply()` that the paint changed, which slices the object again.

## Paint tool

`GLGizmoFuzzySkin` paints the zones. The toolbar id `fuzzy_skin` and the gizmo type `FuzzySkin` stay from the fuzzy skin
painting that was there before, so saved toolbar layouts still find the tool.

- Colors: green, blue, red and the eraser, by default on the keys 1, 2, 3 and E. The right mouse button and Shift with the
  left button erase with any color chosen.
- Tools: circle, triangle and fill. The fill has the modes Smart and Planar for the colors. With the eraser it clears the
  whole connected area of one color, whatever the angle between its faces.

### Section plane

The panel has a slider "Section plane" that cuts the part open, to paint walls the outside hides, as those of holes and
cavities. It sets the section view of the canvas (see [section-view.md](section-view.md)), so it shows the same depth as the
panel of the section button and Alt + mouse wheel, and the cut stays when the tool is closed.

- A cut that starts at 0 % from this slider faces the camera, unlike one from the section button, which keeps the last angle.
  While the part is cut open the plane keeps its angle, so the camera can move around.
- "Reset" sets the depth to 0 %. Neither changes the paint.
- The cut is open: it has no cut face, only a dark edge (`ObjectClipper::set_open_cut()`), so the inner side of the walls
  behind it shows, 20 % darker than the outer side (`darken_inside` in `mm_gouraud`). The other painting tools and the canvas
  keep the cut face. `is_cut_open()` turns this on.
- A wall is painted from inside like from outside. Both are the same triangles, so paint on the inner side of an outer wall is
  paint on that wall. `MeshRaycaster::unproject_on_mesh()` then takes the first facet behind the plane from either side, and
  the circle spreads over facets seen from the side the stroke began on (`Cursor::set_from_inside()`). A stroke that changes
  from inner to outer sides is split there.
- A click only meets faces that are still shown. The circle paints up to the plane. The triangle tool and the fill work on
  whole triangles: the one clicked is painted beyond the plane too. A fill leaves out neighbours that reach past the plane.

### Horizontal faces

A face tilted less than 10° to the bed (`TriangleSelector::WallZoneMinTiltDeg`), on the top or the bottom side, takes no
paint. `TriangleSelector::flat_facets()` finds these faces from the placement of the part, and `set_locked_facets()` hands
them to the selector:

- No tool changes a locked facet, the eraser included. "Erase all" clears them too.
- A fill stops at a locked facet. A brush reaches past it to the faces around.
- The rule holds for each triangle, so a curved surface is locked where its triangles get flat.

When an object is turned after painting, the paint on a face that is now flat stays stored but is not shown. It shows again
once the face is steeper.

## Settings

The group "Painted zones" holds one speed and one X-Y compensation for each color. They are options of the object
(`PrintObjectConfig`), so each object can have its own.

## Which wall belongs to a zone

`PrintObject::slice_volumes()` keeps a `WallZoneMap` for each layer with paint in `Layer::wall_zones`. `painted_contours()`
projects the painted facets onto the outline of the layer before any compensation, the way multi-material painting does, and
leaves out facets tilted less than 10 degrees to the bed. `zone_at()` gives the zone of the nearest place of the outline, so an
inner wall belongs to the zone of the outer wall beside it. A line between two faces belongs to both, see below. The slices are not split into regions: walls run through the border
of a zone, and infill and surfaces do not depend on the paint.

### A line between two faces

A line can have a painted face on each side: green on the one, red on the other. It then takes the lower of the two speeds, and
both faces move by the smaller of the two compensations, whatever its sign. Of two opposite shifts of the same size the negative
one applies.

- Only painted faces count. Next to an unpainted face the value of the painted one applies. The unpainted face does not move.
- A painted zone left at 100 % or 0 mm counts with that value.
- The rule holds for each place along the wall. Where the paint of one of the faces changes, the speed changes and the shift
  ramps as at any border of a zone.

`face_toward()` looks to both sides across the line for the nearest face that looks that way, so a wall behind a gap never
counts. The line is between the two faces when the farther one is less than half a line width farther away than the nearer one:

| Line | Takes both faces |
| --- | --- |
| The single line of a thin wall, classic or Arachne | yes |
| Two outer walls that overlap by more than half their width | yes |
| Two outer walls side by side | no, each has the zone of its own face |
| The middle one of an odd number of lines | yes |

The X-Y compensation comes before the lines, so it goes by the thickness of the wall: up to `shared_wall_width()`, before or
after the wall moves, both faces move alike. That is one line width, one and a half where `outer_wall_overlap` lets two outer
walls overlap by more than half, and with Arachne the width it splits a single line at. The slices thus depend on the
width of the outer wall, and are made again when it changes (`PrintObject::wall_zones_move_walls()`).

## Speed

`wall_zone_green_speed`, `wall_zone_blue_speed` and `wall_zone_red_speed` are shares of 10 to 300 %, 100 % by default, of the
speed the wall would print at without the paint, overhang and inward speeds included. They apply to outer, inner and overhang
walls. `GCode::_extrude()` calls `apply_wall_zone_speeds()`, which adds a point to the path where it crosses the border of a zone.
The line runs on through it with the same extrusion per mm.

- A share above 100 % is left out on the first layer, on the layers slowed down after it, on scarf joints and where resonance
  avoidance slows the wall down.
- Within one path, speeds that differ by less than 1 mm/s are not told apart, as for the overhang speeds.
- The minimum layer time can slow a layer down further.
- A changed speed only needs the G-code to be exported again; a changed X-Y compensation slices again.

At 100 % and 0 mm the G-code is the same as without paint.

## X-Y compensation

`wall_zone_green_xy_compensation`, `wall_zone_blue_xy_compensation` and `wall_zone_red_xy_compensation` move the walls of a
zone, from -1 to 1 mm, 0 by default. **A positive value moves the wall away from the material: an outer contour grows and a
hole gets smaller. A negative value moves it into the material: an outer contour shrinks and a hole gets bigger.** This is the
sign of the X-Y contour compensation and the compensation by slope; the X-Y hole compensation has the opposite one. Each wall
moves by the value, so the diameter of a hole painted all around changes by twice the value: at +0.1 mm it is 0.2 mm smaller.

The shift is added to the compensation by slope in the same step, `compensate_slopes()`, before the X-Y contour, X-Y hole and
elephant foot compensation (see [slope-compensation.md](slope-compensation.md)). Zone and lean are both taken from the outline
as sliced. The first layer moves too, as a zone needs no layer below. Everything generated from the outline follows. The speeds
are measured as if the wall had not moved.

### Ramp at the border of a zone

`ramp_wall_zone_shifts()` ramps the shift up along the wall, 1 mm of shift over 10 mm of wall. The ratio is the constant
`wall_zone_ramp_ratio`. The ramp is thus 10 times as long as the difference of the shifts at the border:

| Border | Difference | Ramp | Where it lies |
| --- | --- | --- | --- |
| Unpainted to 0.1 mm | 0.1 mm | 1 mm | inside the paint, the unpainted wall does not move |
| Unpainted to 1 mm | 1 mm | 10 mm | inside the paint, the unpainted wall does not move |
| 0.2 mm to -0.1 mm | 0.3 mm | 3 mm | half on each side of the border |

- At a corner of 30 degrees or more there is no ramp: each wall has its full shift right from the corner.
- A painted patch with unpainted wall on both sides reaches its full shift only if it is longer than two ramps, 2 mm at 0.1 mm.
- A patch too short to get from one neighbour to the other at this ratio takes a steeper ramp over its whole length.
- The ramp runs along the wall only. From layer to layer, at the upper and lower edge of the paint, the shift is a step.

An object that is also painted with colors for several filaments gets no X-Y compensation at all, with a warning. The speeds
of the zones still apply.

## Project file

The 3MF writes the paint per triangle in the attribute `paint_wall_zones`, encoded like `paint_color`. A program that does
not know the attribute ignores it.

## Painted fuzzy skin of older projects

Fuzzy skin is a setting for whole walls (`fuzzy_skin`) and is not painted. A project can still hold painted fuzzy skin in
the attribute `paint_fuzzy_skin`. It is read into `ModelVolume::fuzzy_skin_facets` and written back, so the file keeps it for
other programs, but slicing does not use it, and it is not turned into a zone. Loading such a file shows a notice.

## Tests

- `tests/libslic3r/test_slope_compensation.cpp`: the length and place of the ramps, corners, closed walls and short patches.
- `tests/fff_print/test_wall_zones.cpp`: a painted hole gets smaller at +0.1 mm and bigger at -0.1 mm; the unpainted walls stay;
  the speeds do not change by the shift.
- `tests/fff_print/test_wall_zones.cpp`: the speed of painted walls, the point at the border, and the same G-code at 100 %.
- `tests/fff_print/test_wall_zones.cpp`, tag `[BothFaces]`: the speed and the compensation of thin walls painted on one or both
  faces, of thick walls, and around a corner.
- `tests/libslic3r/test_config.cpp`: the defaults and limits of the settings.
- `tests/libslic3r/test_wall_zones.cpp`: the zones survive saving and loading, next to painted fuzzy skin. Each tool leaves
  faces under 10° alone, and the eraser clears with each tool.
- `tools/mcp/test_gizmos.py`: color, eraser, undo and the horizontal face in the running program.
- `tests/fff_print/test_printobject.cpp`: painted fuzzy skin does not change the walls.
