# Contour compensation by slope

A wall prints at a different speed by its slope ([overhang-speed.md](overhang-speed.md)), and at a different speed the
line comes out wider or narrower, so the surface no longer lies where the model has it. Six values move the wall to make
up for that, in mm, each added to "X-Y contour compensation" (`xy_contour_compensation`), which stays the compensation of
vertical walls:

| Setting | Wall |
|---|---|
| `xy_slope_compensation_25`, `_100`, `_175`, `_250` | sticks out by 25 %, 100 %, 175 %, 250 % of the layer height |
| `xy_slope_compensation_inward_25`, `_inward_100` | leans in by 25 %, 100 % of the layer height |

They sit under "X-Y contour compensation" and can be set per object. A positive value moves the wall away from the
material, a negative one into it, for the walls of holes too: a positive value makes a sloped hole smaller. (The X-Y hole
compensation has the opposite sign.) The settings take -1 to 1 mm; slicing limits a stored value to that as well
(`SlopeCompensation::limit`). At 0, the default, nothing is measured and the slices stay as they are.

## Where the walls move

`PrintObject::slice_volumes()` moves the outline of each layer (`compensate_layer_slopes()`), before the X-Y and elephant
foot compensation and before any wall is generated. Outer and inner walls, infill, top and bottom surfaces, seams and the
height shift are all generated from the moved outline, so the spacing of the lines and their extrusion follow without
handling of their own, with either wall generator. The compensation works whether overhang speeds are on or not.

Before any layer moves, the merged slices of every layer are kept in `Layer::uncompensated_lslices`. The lean is measured
between those, so the move of one layer does not change the lean of the next.

`compensate_slopes()` (`SlopeCompensation.cpp`) goes along each contour and hole:

1. Each edge is measured at the middle of pieces of at most 0.5 mm: how far straight out or in the same wall lies in the
   outline below, over the layer height. Next to a corner the nearest edge below, which the speeds are measured to, can
   belong to the other wall. A sloped neighbour cuts the end of a wall off below; those pieces take the lean of the rest
   of their wall. Where the wall is not found within three layer heights anywhere else, it is a ledge and gets the last
   value.
2. `SlopeCompensation::at()` gives the move for the lean: 0 up to the 5 % tolerance of vertical walls, linear between the
   thresholds, and held past 250 % outward and 100 % inward.
3. Each piece moves along the normal of its wall. At a corner the two walls are extended to where they meet, so a vertical
   wall next to a sloped one stays in its plane. Edges that turn by less than 30 degrees are facets of one curved wall and
   share the move of their corner. Corners too sharp to extend are cut off.
4. Walls that crossed each other are cleaned up by a union, which also joins islands that grew into each other.

The shift of painted wall zones ([wall-zones.md](wall-zones.md)) is added to the move of each piece, with pieces of at most
0.1 mm.

In a layer of several regions only the outer walls move. What the outline loses is cut from every region, what it gains
goes to the region next to it; the borders between regions stay.

## Speeds

With a compensation, `ExtrusionQualityEstimator` measures the lean between the uncompensated outlines, and takes the
position of a line as if its wall had not moved, so a wall keeps the speed it has without the compensation. Without
overhang speeds, where only the overhang fan depends on the overhang, the line itself is measured as printed.

## What it does not cover

- The first layer of an object has no layer below, so it is not compensated.
- A vertical wall that starts on a wider layer counts as leaning in by 100 % on its first layer, as for the speeds. That
  one layer moves and can show as a line.
- The two faces of a thin web move on their own, so the web gets wider or narrower, and the number of lines in it can
  change. A web narrower than the values move it disappears.
- Color painting drops every X-Y compensation of the object, with a warning.
- A Precise Seam modifier restores the surface by the fixed X-Y compensation only, so on a sloped wall it can be off by
  the compensation of the slope.

## Tests

`tests/libslic3r/test_slope_compensation.cpp` checks the values between the thresholds and past them, and the moved
outline of vertical and sloped walls, corners, holes, thin webs, ledges and mixed signs.
`tests/fff_print/test_extrusion_processor.cpp` slices a wedge: inner and outer walls move together with either wall
generator, vertical walls stay, the speeds are those without the compensation, and no arcs are written.
`tests/libslic3r/test_config.cpp` checks the defaults and the limits of the settings.
