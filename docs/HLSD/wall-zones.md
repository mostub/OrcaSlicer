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

## Project file

The 3MF writes the paint per triangle in the attribute `paint_wall_zones`, encoded like `paint_color`. A program that does
not know the attribute ignores it.

## Painted fuzzy skin of older projects

Fuzzy skin is a setting for whole walls (`fuzzy_skin`) and is not painted. A project can still hold painted fuzzy skin in
the attribute `paint_fuzzy_skin`. It is read into `ModelVolume::fuzzy_skin_facets` and written back, so the file keeps it for
other programs, but slicing does not use it, and it is not turned into a zone. Loading such a file shows a notice.

## Tests

- `tests/libslic3r/test_wall_zones.cpp`: the zones survive saving and loading, next to painted fuzzy skin.
- `tests/fff_print/test_printobject.cpp`: painted fuzzy skin does not change the walls.
