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

They replace the general options for amount, extra amount on restart, both speeds, wiping, wipe distance and the amounts
before and after the wipe, and what a filament overrides of them (`BeckhoffRetraction::replaced_options`). For Beckhoffcode those are
hidden and have no effect, but keep their stored values, so changing the G-code flavor brings them back. The effective values are:

| Option | Value |
| --- | --- |
| Amount | 1 mm of filament |
| Speed of a retraction that stands still | 100 mm/s |
| Wiping | on with a retraction time, off without |
| Wipe distance | the wipe length, less what a negative retraction offset puts on the line; 0 with a retraction time of 0 |
| Extra amount, amounts before and after the wipe | 0 |

The file states neither amount nor speed of a standing retraction. The preview and the time estimate need them.
When to retract and the Z hop stay with the general options.

## The offsets

An offset moves the end or the start of the line and never adds a travel: the line gets longer or shorter, and its retraction or
unretraction joins it without a gap.

    retraction   RA ───── RE     exactly the wipe length long; RA = where the line ends now
    unretraction EA ───── EE     exactly the unretraction length long; EA = start of the line + unretraction offset

| Offset | Closed wall | Any other line |
| --- | --- | --- |
| Retraction, positive | printed on over its own start, at most once around | keeps its end |
| Retraction, negative | ends earlier | ends earlier |
| Unretraction, positive | starts later, with the unretraction on it | the same |
| Unretraction, negative | printed from EE on, where that lies in front of the line | EA at most the unretraction length in front of the line |

- **Printed on** means with the flow, the speed and the line type of the line next to it. Only a closed wall has a track there. Behind or
  in front of any other line the track leads back over the line itself, which would print it twice.
- **Ends earlier:** the retraction lies on the line. Where the offset is larger than the wipe length, RE lies on the line too, and the
  line ends there: the lift and the travel start at RE instead of travelling to the old end first.
- The amount of filament changes with the length of the lines.

`GCode` leads the nozzle to the moved ends and marks each of these moves with a line of its own in front of it
(`BeckhoffRetractionFilter::offset_tag()`). `GCode::offset_line_end()` does so in front of the retraction, `GCode::travel_to()` at the
end of the travel. The filter makes the marked moves a part of the line, or leaves them out together with the part of the line they
stand for (`apply_offsets()`). The marks never reach the file. The filter alone knows the flow and the speed at the end of a line, as
the cooling runs before it. `GCode` books the difference with `Extruder::count_filament()`, so the amounts in the file are those of the
preview.

## The nozzle's path

Both windows lie on the printed line and at its height, so the slicer leads the nozzle along it as far as they need:

- **Behind a line** it wipes up to RE: over the start of a closed wall and on, or back over any other line. The wipe follows the
  `NozzleTrack` of the line, which goes on over the lines before and never ends short of RE. Only a wipe led off the line on
  purpose ("Wipe inward", "Wipe on loops") keeps its own path, and such a line does not get longer. The Z hop starts at RE.
- **In front of a line** the travel ends at EA on the line's own track, a `NozzleTrack` ([nozzle-track.md](nozzle-track.md)). The
  nozzle descends there, or along the track in front of it with "Lower along the printed line", and follows the track to the start.
  The track of a closed wall is its end, which is not printed yet, so
  the nozzle moves in the direction of print. That of any other line is the line itself, against the direction of print:
  behind its start there is mostly another wall. On a line that is too short the nozzle goes back and forth, or around the wall
  again. The first line of the print has this approach too, but comes down vertically, as the start G-code decides where the nozzle
  comes from.

This applies to a travel with a retraction. "Wipe before external loop" has no effect with an unretraction time, as it would
lead the nozzle to another place.

The retraction behind the last line of the print or of an object is one like any other, with its offset, its wipe and, with "Lift
along the printed line", its lift (`GCode::retract_behind_last_line()`). What follows is the end G-code, which stays as it is and still gets
the height of the last layer, or the way to the next object. Without that option the end G-code alone lifts the nozzle.

In front of a tool change the retraction moves as well. A mark ends it there (`tool_change_tag()`), as the filament change G-code
may retract on its own. The unretraction behind a tool change stands still.

## Windows on the path

The filter divides moves and gives them another E and F. It collects a line, the travel after it
(wipe, Z hop, travel, descent, approach) and the next line, and lays the two windows on it.

Positions are measured along the XYZ path. A move is divided where a window starts or ends, with Z interpolated and an arc
divided around its centre. So a move has one direction: before the window the line extrudes, inside it retracts. After a window the
F of the G-code is written again.

The unretraction never lies in a descent. `BeckhoffRetraction::unretract_begin()` and `retract_begin()` place the windows for both the
slicer and the filter.
For that the slicer has to know the line the way the filter sees it: a gap fill consists of a path for each width, so
`GCode::set_line_start()` joins the paths that follow each other without a travel, also where each is a fill of its own.

## Filament

Dividing a retraction does not change how much filament a print uses. Only the offsets do, by the length of the lines:

- The amount of a retraction is spread over its window by length, and so is that of an unretraction.
- A retraction that lies on the line takes the place of its filament.
- An unretraction adds to the filament of the line it lies on.

## Preview and time

The moves of a window stand between tags, which `GCodeProcessor` reads and the converter drops:

    ;BECKHOFF_RETRACT_START
    ;BECKHOFF_RETRACT_END
    ;BECKHOFF_UNRETRACT:<refill>
    ;BECKHOFF_UNRETRACT_END
    ;BECKHOFF_LINE_START:<x>,<y>
    ;BECKHOFF_LINE_END:<x>,<y>

The share splits the E of the next move: what only refills the nozzle, and the line itself. The line alone decides the drawn width, and
the refill does not count as used. The last two state where a line with a moved end would start or end without it, and keep the seam
there.

A retracting move is a wipe, and nothing else is one. The legend therefore states the number of
retractions times the wipe length. An unretracting move is a travel, or its line where it lies on one. A marker shows the start of the
retraction and the end of the unretraction. The time estimate takes length / F for these moves, without ramps or machine limits.

An unretracting move keeps that type, as the time, the filament and the seam depend on it, and carries the flag
`MoveVertex::unretracts` besides. The two line type views draw it in a color of its own (`EOptionType::UnretractPaths`), whether
its line or travel is shown or not; hidden, it looks like its line or travel again. Around a closed wall the wipe and the
unretraction often lie on the same place, so the unretraction is drawn wider and below the wipe. The legend states the length
and number of the unretractions, but not their time, which the lines and travels contain. The length of the travels leaves them out. A wipe or an unretraction with
bends consists of several moves and counts once.

## Limits

- A retraction starts at most half a line in front of its end, and not in what the unretraction at the start of the line took.
- An unretraction leaves the end of a line to its retraction, but takes at least half of the line. Where the line is too short, it
  starts further in front of it.
- The windows keep their lengths on every line of at least 0.1 mm. Only without such a track do the windows shrink or a
  retraction continue into the travel. The times stay, so the moves get slower.
- A line moves its ends only as far as it is level, so less on the rising parts of a wall with height shift, and not in a spiral vase.
- The time decides the speed, also above that of the outer wall.
- The speed is at least 1 mm/s, below which a move takes less than its time, and at most the travel speed, above which it
  takes longer.
- Without any path, or with a length of 0, the retraction stays on a line of its own.
- Custom G-code (`;TYPE:Custom`), the prime tower and what follows a tool change up to the next line are passed on as they are.
- The minimum layer time of the cooling is reached before the filter runs, with the standing retraction in it.

## Accuracy

The time is exact for a constant speed, up to the rounding of the coordinates. The file has no acceleration, so the control
decides the rest. If it stops at both ends of the window, the move takes about `v / a` longer: 10 ms more at 10 mm/s and
1000 mm/s². Turns inside the window and jerk limits add to that.
