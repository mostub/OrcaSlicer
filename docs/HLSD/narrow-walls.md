# Narrow walls

## Purpose

A classic wall line has a fixed width. Where the model is too narrow for the lines on both sides of a wall, something has
to give: the place of the lines, or one of the lines. This is decided in `PerimeterGenerator::process_classic()` before
the first line is laid. Arachne varies the line width instead and is not affected.

## Which rule applies

`wall_cross_section()` (`OuterWallOverlap.hpp`) tells how many lines a wall of a given width holds.

| Wall | Result |
| --- | --- |
| holds all its lines | nothing changes |
| holds two lines only if they move apart | `grow_for_walls()` widens the model there, both lines move outwards by half of what is missing |
| narrower than one line | one line along its middle, of the full width |
| between the contour and a hole, narrower than one line on part of the way | the contour has priority, see below |

## The contour has priority

`holes_with_narrow_place()` finds the holes whose wall to the contour holds two lines at one place and only one at
another, such as the eye at the end of a key fob. Without a rule of its own the area inside the lines would end there: the
line of the contour would turn back around the hole, and a separate line would cover the narrow part.

`walls_along_contour()` lays the outer walls of such an island:

- The line of the contour comes from the contour alone. It is closed and lies half a line inside the contour everywhere. A
  wall narrower than the line is therefore exact on the outside, and the line reaches into the hole by the difference.
- The line of the hole ends where it would come closer to the contour line than `outer_wall_overlap` allows, with a tenth
  of that distance as tolerance. It is an open line with the role, overhangs, fuzzy skin, direction and place in the wall
  sequence of a hole's loop (`PerimeterGeneratorLoop::open_hole_walls`). A piece shorter than a line width is left out.
- The wall beside such a hole does not grow.
- The area inside the lines stays as if the hole had its line all around, so inner walls and infill keep their distance.
  No infill goes where the line is missing.

With a limited [overhang distance](overhang-distance.md) the rule leaves out a hole where the line of the contour would reach
too far over the layer below.

A wall that is the same all around a hole, as that of a tube, and one that holds two lines everywhere, even if moved
apart, keep the other rules, and so do walls with the contour on both sides, where neither side can have priority. A
spiral vase has only one line.

## The gap beside the hole

Between the contour line and a hole without a line a gap of up to one line distance may be left. The ordinary gap fill takes
it, as wide as it is. The [thresholds](gap-fill-thresholds.md) choose whether it is filled, but not how wide the line is: a
line of the infill width would reach into the hole.

## Ends of single lines

The line along the middle of a narrow part follows the medial axis of what the loops leave. Beside a wider part that axis
turns towards the outline. `end_lines_beside_loops()` cuts the line where it starts to turn and leads it on to the line of
the wider part, so the wall is closed.

- `line_end_distance` is the distance from the end of the line to the middle of the line it joins, in mm or as a share of the
  outer wall width, up to one width. At 0, the default, it ends in the middle. At half a width it ends at the edge of its
  neighbor, where the medial axis does, so a line that was not cut stays as it is.
- The line goes on the way that reaches out of the model least, and of those the short and straight one. It never crosses the
  outline. Where no line is in reach that way, the end stays.
- The neighbors are the loops and the open lines beside a hole. An end at which another single line goes on is left alone, as
  is the free end of a thin wall.

A strut between two loops that is hardly longer than wide leaves so short a medial axis that `ExPolygon::medial_axis()` drops
it. `is_strut()` recognizes it by the two places where its outline leaves that of the model, and the line comes from the middle
of the model around it. What is left in a corner beside one loop has only one such place and gets no line.

The [overhang distance](overhang-distance.md) takes back what reaches too far over the layer below, here as everywhere. A spiral
vase gets neither longer ends nor lines for struts.
