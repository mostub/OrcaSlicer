# Beckhoff retraction

A Beckhoffcode file states only the direction of the extruder, in steps of 0.00001. A retraction on a line of its own
is therefore a move of no length, and its F cannot give it a duration. With a retraction or unretraction time set, the
export puts them into XYZ moves instead, whose speed makes them last that time:

    F = length / time * 60        1.2 mm in 120 ms: F600

## Where it happens

Only the export changes. `beckhoff_code_convert()` (`BeckhoffCode.cpp`) reduces the finished G-code when it is saved or
sent (`PostProcessor.cpp`), and for the text of the G-code window (`GCodeViewer.cpp`), which shows what is saved. Slicing,
the generated G-code, the drawn preview and the time estimate know nothing of it. The command line writes the generated G-code.

`BeckhoffRetraction` holds the values, read from the process options `beckhoff_retract_time`, `beckhoff_wipe_length`,
`beckhoff_retract_offset`, `beckhoff_unretract_time`, `beckhoff_unretract_length` and `beckhoff_unretract_offset`. Each
time turns on its own half. At 0, the default, that half is written as the G-code has it, and with both at 0 the file is
the same as without the feature.

## Windows on the path

Apart from the length of the wipe, the nozzle's path never changes: moves are only divided, and get another E and F. The
converter collects a line, the travel after it (wipe, Z-hop, travel, descent) and the next line, and lays two windows on
that path:

- The retraction starts at the end of the line plus its offset and is as long as the wipe length.
- The unretraction ends at the start of the next line plus its offset and is as long as the unretraction length.

Positions are measured along the XYZ path. A move is divided where a window starts or ends, with Z interpolated and an arc
divided around its centre. So a move has one direction: before the window the line extrudes, inside it retracts. Every piece
of a window carries a step of 0.00001, as every extruding line does, and all pieces together take the set time. What is left
of a line behind a retraction that ended on it is a travel. After a window the F of the G-code is written again.

With a retraction time set, the wipe length replaces the wipe distance, so the wipe distance has no effect on the file. The
converter gives the wipe between the wipe tags that length. It cuts a longer wipe, and continues a shorter one over the
collected line the way it went: back over an open line, on over the start of a loop. The Z-hop moves along with the end of
the wipe and keeps its length and height, a sloped one keeps heading for the end of the travel. The preview shows the wipe
distance, since it draws the generated G-code. The amounts before, during and after the wipe have no effect, since E has no amount.

Three wipes keep a shorter length, and the retraction continues into the travel: one over a line shorter than the wipe
length, one that does not lie on the line (wipe inward), and a missing one (wiping disabled or a wipe distance of 0), as the
G-code does not tell where it would go.

## Limits

- At most half of a line belongs to a window, so a short line is not lost and the windows at its two ends do not meet.
- Where the path is too short for both windows, the offsets into the travel are given up first. Then both windows shrink by
  the same share. The times stay, so the moves get slower.
- The speed is at least 1 mm/s, below which a move takes less than its time, and at most the travel speed, above which it
  takes longer.
- Without any path, or with a length of 0, the retraction stays on a line of its own.
- Custom G-code (`;TYPE:Custom`), the prime tower and a travel with a tool change are written as they are.

## Accuracy

The time is exact for a constant speed, up to the rounding of the coordinates. The file has no acceleration, so the control
decides the rest. If it stops at both ends of the window, the move takes about `v / a` longer: 10 ms more at 10 mm/s and
1000 mm/s². Turns inside the window and jerk limits add to that.
