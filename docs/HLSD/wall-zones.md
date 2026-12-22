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

## Project file

The 3MF writes the paint per triangle in the attribute `paint_wall_zones`, encoded like `paint_color`. A program that does
not know the attribute ignores it.

## Painted fuzzy skin of older projects

Fuzzy skin is a setting for whole walls (`fuzzy_skin`) and is not painted. A project can still hold painted fuzzy skin in
the attribute `paint_fuzzy_skin`. It is read into `ModelVolume::fuzzy_skin_facets` and written back, so the file keeps it for
other programs, but slicing does not use it, and it is not turned into a zone. Loading such a file shows a notice.

## Tests

- `tests/libslic3r/test_wall_zones.cpp`: the zones survive saving and loading, next to painted fuzzy skin. Each tool leaves
  faces under 10° alone, and the eraser clears with each tool.
- `tools/mcp/test_gizmos.py`: color, eraser, undo and the horizontal face in the running program.
- `tests/fff_print/test_printobject.cpp`: painted fuzzy skin does not change the walls.
