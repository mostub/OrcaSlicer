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
inner wall belongs to the zone of the outer wall beside it. The slices are not split into regions: walls run through the border
of a zone, and infill and surfaces do not depend on the paint.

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

## Project file

The 3MF writes the paint per triangle in the attribute `paint_wall_zones`, encoded like `paint_color`. A program that does
not know the attribute ignores it.

## Painted fuzzy skin of older projects

Fuzzy skin is a setting for whole walls (`fuzzy_skin`) and is not painted. A project can still hold painted fuzzy skin in
the attribute `paint_fuzzy_skin`. It is read into `ModelVolume::fuzzy_skin_facets` and written back, so the file keeps it for
other programs, but slicing does not use it, and it is not turned into a zone. Loading such a file shows a notice.

## Tests

- `tests/fff_print/test_wall_zones.cpp`: the speed of painted walls, the point at the border, and the same G-code at 100 %.
- `tests/libslic3r/test_config.cpp`: the defaults and limits of the settings.
- `tests/libslic3r/test_wall_zones.cpp`: the zones survive saving and loading, next to painted fuzzy skin. Each tool leaves
  faces under 10° alone, and the eraser clears with each tool.
- `tools/mcp/test_gizmos.py`: color, eraser, undo and the horizontal face in the running program.
- `tests/fff_print/test_printobject.cpp`: painted fuzzy skin does not change the walls.
