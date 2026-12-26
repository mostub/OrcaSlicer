# Beckhoff retraction

A Beckhoffcode file states only the direction of the extruder, in steps of 0.00001. A retraction on a line of its own
is therefore a move of no length, and its F cannot give it a duration. With a retraction or unretraction time set, the
slicer puts them into XYZ moves instead, whose speed makes them last that time:

    F = length / time * 60        1.2 mm in 120 ms: F600

## Where it happens

The slicer generates the retraction, so the preview, the time estimate, the G-code window and the saved file all show the same:

- `Print::apply()` calls `BeckhoffRetraction::replace_retraction_options()`. From there on every part of the slicer that
  retracts, wipes or plans a travel works with the effective values.
- `GCode::GCodeOutputStream` passes the G-code through `BeckhoffRetractionFilter`, behind every other filter and in front of
  the file and `GCodeProcessor`. It moves the standing retractions into the path. It comes last because pressure advance,
  cooling, fan and spiral vase stages have to see plain lines first.
- `beckhoff_code_convert()` (`BeckhoffCode.cpp`) reduces the G-code to the words the control reads when it is saved or sent
  (`PostProcessor.cpp`) and for the G-code window (`GCodeViewer.cpp`). It converts line by line and knows nothing of
  retractions.

## Options

The process options `beckhoff_retract_time`, `beckhoff_wipe_length`, `beckhoff_retract_offset`, `beckhoff_unretract_time`,
`beckhoff_unretract_length` and `beckhoff_unretract_offset` hold the values. Each time turns on its own half. At 0, the
default, that half stands still on a line of its own.

They replace the general options for amount, extra amount on restart, both speeds, wipe distance and the amounts before and
after the wipe, and what a filament overrides of them (`BeckhoffRetraction::replaced_options`). For Beckhoffcode those are
hidden and have no effect, but keep their stored values, so changing the G-code flavor brings them back. The effective values are:

| Option | Value |
| --- | --- |
| Amount | 1 mm of filament |
| Speed of a retraction that stands still | 100 mm/s |
| Wipe distance | the wipe length; 0 with a retraction time of 0 |
| Extra amount, amounts before and after the wipe | 0 |

The file states neither amount nor speed of a standing retraction. The preview and the time estimate need them.
When to retract, whether to wipe and the Z hop stay with the general options.

## Windows on the path

The nozzle's path never changes: moves are only divided, and get another E and F. The filter collects a line, the travel
after it (wipe, Z hop, travel, descent) and the next line, and lays two windows on that path:

- The retraction starts at the end of the line plus its offset and is as long as the wipe length.
- The unretraction ends at the start of the next line plus its offset and is as long as the unretraction length.

Positions are measured along the XYZ path. A move is divided where a window starts or ends, with Z interpolated and an arc
divided around its centre. So a move has one direction: before the window the line extrudes, inside it retracts. What is left
of a line behind a retraction that ended on it is a travel. After a window the F of the G-code is written again.

A line may consist of several paths. For Beckhoffcode a wipe therefore goes on over the extrusion right before its path until
it is as long as the wipe length (`continue_wipe_path()` in `GCode.cpp`). A wipe that is still shorter, because its line is,
continues into the travel. So does a disabled one, whose retraction starts with the travel.

## Filament

Dividing a retraction does not change how much filament a print uses:

- The amount of a retraction is spread over its window by length, and so is that of an unretraction.
- A retraction that starts on the line takes the place of filament. That filament comes with the next unretraction.
- An unretraction that reaches into the line adds to the filament of the line.

## Preview and time

The moves of a window stand between tags, which `GCodeProcessor` reads and the converter drops:

    ;BECKHOFF_RETRACT_START
    ;BECKHOFF_RETRACT_END
    ;BECKHOFF_UNRETRACT:<refill>,<displaced>
    ;BECKHOFF_UNRETRACT_END

The two shares split the E of the next move: what only refills the nozzle, and what belongs to a line whose end the
retraction took. The rest is the line itself. It alone decides the drawn width, and the refill does not count as used.

A retracting move is drawn as a wipe, an unretracting one as a travel, or as its line where it lies on one. A marker shows the
start of the retraction and the end of the unretraction. The time estimate takes length / F for these moves, without ramps
or machine limits.

## Limits

- At most half of a line belongs to a window, so a short line is not lost and the windows at its two ends do not meet.
- Where the path is too short for both windows, the offsets into the travel are given up first. Then both windows shrink by
  the same share. The times stay, so the moves get slower.
- The speed is at least 1 mm/s, below which a move takes less than its time, and at most the travel speed, above which it
  takes longer.
- Without any path, or with a length of 0, the retraction stays on a line of its own.
- Custom G-code (`;TYPE:Custom`), the prime tower and a travel with a tool change are passed on as they are.
- The minimum layer time of the cooling is reached before the filter runs, with the standing retraction in it.

## Accuracy

The time is exact for a constant speed, up to the rounding of the coordinates. The file has no acceleration, so the control
decides the rest. If it stops at both ends of the window, the move takes about `v / a` longer: 10 ms more at 10 mm/s and
1000 mm/s². Turns inside the window and jerk limits add to that.
