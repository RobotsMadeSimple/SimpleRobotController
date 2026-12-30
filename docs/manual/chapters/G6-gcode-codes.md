# Code Reference

## G codes

| Code | What it does |
|---|---|
| `G0` | Rapid move |
| `G1` | Straight move at the feed |
| `G2` `G3` | Arc, clockwise and counter-clockwise |
| `G4 P` | Wait, in seconds |
| `G17` `G18` `G19` | Arcs in XY, ZX, YZ |
| `G20` `G21` | Inches, millimetres |
| `G28` | Home the robot |
| `G80` | End the motion mode. The next move needs its own `G0` to `G3` |
| `G90` `G91` | Absolute, relative positions |
| `G90.1` `G91.1` | Arc centres as positions, or measured from the arc's start (the default) |
| `G92` | Set the current position. `G92.1` and `G92.2` undo it |
| `G10 L20 P1` | The same as `G92` |

## M codes

| Code | What it does |
|---|---|
| `M0` `M1` | Pause |
| `M2` `M30` | End |
| `M3` `M4` `M5` | Spindle or laser on, on, off |
| `M6` | Tool change |
| `M7` `M8` `M9` | Coolant or torch on, on, off |

## Letters

| Letter | Meaning |
|---|---|
| `X` `Y` `Z` | Position |
| `A` or `C` | Position of the extra axis. See [The A Axis](#gcode-axis) |
| `I` `J` `K` | Arc centre along X, Y, Z |
| `R` | Arc radius |
| `F` | Feed per minute |
| `P` | Seconds, for `G4` |
| `S` | Spindle speed |
| `T` | Tool number |
| `N` `O` `*` | Line number, program number and checksum. Skipped |

Small and capital letters mean the same, and `G01` is the same as `G1`.

## Skipped codes

These are skipped because leaving them out changes nothing: `G40`, `G49`, `G54`, `G61`, `G61.1`, `G64`,
`G94`, `G97`, `G98`, `G99`, `M48`, `M49`, and `G43` with its `H`.

## Codes that are not supported

A program with one of these does not start. The check names the line. Most can be switched off in the
CAM program's post processor.

| Code | What to do instead |
|---|---|
| `G73`, `G81` to `G89` | Drilling cycles. Turn canned cycles off in the post processor |
| `G41` `G42` | Cutter compensation. Compensate in the CAM program |
| `G53`, `G55` to `G59` | Machine coordinates and other work offsets. Use the program's Zero |
| `G38` | Probing |
| `M98`, `#1`, `[1+2]` | Subprograms, variables and expressions |
| `B`, `E` | A second extra axis, and extruders |

## When something is wrong

| Message | Cause |
|---|---|
| The arc's end is not on its circle | `I J` or the end point is wrong. Often the file uses `G90.1` centres, or was rounded too much |
| This arc has no start point | The arc comes before the first full position. Add a `G0 X Y` above it |
| The feed (F) must be more than 0 | An `F0`, usually left by the post processor |
| An arc can't turn A at the same time | Take `A` off the arc's line, or draw the curve with short `G1` lines |
| Out of reach | The robot got to a point it cannot reach and stopped there. Move the zero or the part |
