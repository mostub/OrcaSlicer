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
| Wipe distance | the wipe length plus the retraction offset, at least 0; 0 with a retraction time of 0 |
| Extra amount, amounts before and after the wipe | 0 |

The file states neither amount nor speed of a standing retraction. The preview and the time estimate need them.
When to retract and the Z hop stay with the general options.

## The nozzle's path

    retraction   RA ───── RE     exactly the wipe length long; RA = end of the line + retraction offset
    unretraction EA ───── EE     exactly the unretraction length long; EA = start of the line + unretraction offset

Both lie on the printed line and at its height, so the slicer leads the nozzle along it as far as they need:

- **Behind a line** it wipes up to RE: over the start of a closed wall and on, or back over any other line. The wipe distance is
  therefore the wipe length plus the offset, and longer behind a line too short to begin the retraction at its offset
  (`BeckhoffRetraction::wipe_distance()`). The wipe follows the `NozzleTrack` of the line, which goes on over the lines before
  and never ends short of RE. Only a wipe led off the line on purpose ("Wipe inward", "Wipe on loops") keeps its own path.
  The Z hop starts at RE. Where RE lies in front of the end of the line, the nozzle first travels to that end.
- **In front of a line** the travel ends on the line's own track, a `NozzleTrack` ([nozzle-track.md](nozzle-track.md)), as far away as EA lies in front of the start. The
  nozzle descends there, or along the track in front of it with "Lower along the printed line", and follows the track to the start. The track of a closed wall is its end, which is not printed yet, so
  the nozzle moves in the direction of print. That of any other line is the line itself, against the direction of print:
  behind its start there is mostly another wall. On a line that is too short the nozzle goes back and forth, or around the wall
  again. The first line of the print has this approach too, but comes down vertically, as the start G-code decides where the nozzle
  comes from.

This applies to a travel with a retraction. "Wipe before external loop" has no effect with an unretraction time, as it would
lead the nozzle to another place.

## Windows on the path

The filter never changes the path: moves are only divided, and get another E and F. It collects a line, the travel after it
(wipe, Z hop, travel, descent, approach) and the next line, and lays the two windows on it.

Positions are measured along the XYZ path. A move is divided where a window starts or ends, with Z interpolated and an arc
divided around its centre. So a move has one direction: before the window the line extrudes, inside it retracts. What is left
of a line behind a retraction that ended on it is a travel, and so is the start of a line in front of EA. After a window the F of
the G-code is written again.

The unretraction never lies in a descent. `BeckhoffRetraction::unretract_begin()` places it for both the slicer and the filter.
For that the slicer has to know the line the way the filter sees it: a gap fill consists of a path for each width, so
`GCode::set_line_start()` joins the paths that follow each other without a travel, also where each is a fill of its own.

## Filament

Dividing a retraction does not change how much filament a print uses:

- The amount of a retraction is spread over its window by length, and so is that of an unretraction.
- A retraction that starts on the line takes the place of filament. That filament comes with the next unretraction.
- An unretraction adds to the filament of the line it lies on, and brings that of the line in front of it.

## Preview and time

The moves of a window stand between tags, which `GCodeProcessor` reads and the converter drops:

    ;BECKHOFF_RETRACT_START
    ;BECKHOFF_RETRACT_END
    ;BECKHOFF_UNRETRACT:<refill>,<displaced>
    ;BECKHOFF_UNRETRACT_END

The two shares split the E of the next move: what only refills the nozzle, and what belongs to a line whose end the
retraction took. The rest is the line itself. It alone decides the drawn width, and the refill does not count as used.

A retracting move is a wipe, and nothing else is one: the way from the end of the line to RA, where the offset moves the
retraction away from it, is a travel. It stands between the wipe tags too, so `GCodeProcessor` tells it from the retraction by its
missing E. It keeps the acceleration of a wipe, so the marking has no effect on the time. The legend therefore states the number of
retractions times the wipe length. An unretracting move is a travel, or its line where it lies on one. A marker shows the start of the
retraction and the end of the unretraction. The time estimate takes length / F for these moves, without ramps or machine limits.

An unretracting move keeps that type, as the time, the filament and the seam depend on it, and carries the flag
`MoveVertex::unretracts` besides. The two line type views draw it in a color of its own (`EOptionType::UnretractPaths`), whether
its line or travel is shown or not; hidden, it looks like its line or travel again. Around a closed wall the wipe and the
unretraction often lie on the same place, so the unretraction is drawn wider and below the wipe. The legend states the length
and number of the unretractions, but not their time, which the lines and travels contain. A wipe or an unretraction with
bends consists of several moves and counts once.

## Limits

- A retraction starts at most half a line in front of its end, and not in what the unretraction at the start of the line took.
- An unretraction leaves the end of a line to its retraction, but takes at least half of the line. Where the line is too short, it
  starts further in front of it.
- The windows keep their lengths on every line of at least 0.1 mm. Only without such a track is a positive retraction offset
  given up, do the windows shrink or a retraction continue into the travel. The times stay, so the moves get slower.
- The time decides the speed, also above that of the outer wall.
- The speed is at least 1 mm/s, below which a move takes less than its time, and at most the travel speed, above which it
  takes longer.
- Without any path, or with a length of 0, the retraction stays on a line of its own.
- Custom G-code (`;TYPE:Custom`), the prime tower and a travel with a tool change are passed on as they are.
- The minimum layer time of the cooling is reached before the filter runs, with the standing retraction in it.

## Accuracy

The time is exact for a constant speed, up to the rounding of the coordinates. The file has no acceleration, so the control
decides the rest. If it stops at both ends of the window, the move takes about `v / a` longer: 10 ms more at 10 mm/s and
1000 mm/s². Turns inside the window and jerk limits add to that.
