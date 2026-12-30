# G-code

The controller runs G-code in three ways:

1. **A G-code program**: made in the app with New Program, or imported from a file. It is a normal
   program with one `GcodeProgram` step, so it runs, stops and reports like any other.
2. **A `GcodeProgram` step** in any other program, with other steps before and after it.
3. **A live stream** over TCP or WebSocket, one line at a time.

All three use the same interpreter (`RobotControl/Gcode/GcodeInterpreter.cs`) and move with `MoveL`,
so G-code works on every robot type.

## The whole file is checked first

Before the first move the controller reads the file to the end. It refuses to run, and names the
line, when it finds:

- a code it does not support (see the tables below);
- an arc whose end is not on its circle.

A step that is refused fails with `gcodeInvalid`.

Reach is not part of this check. As in any program, each move is checked just before it runs, and one
the robot cannot reach stops the program there with `outOfReach`. A `Try` can catch both.

## Where X0 Y0 Z0 is

The step's `zero` field (`gcodeZero`) puts the file's zero:

| `zero=` | The file's zero is |
|---|---|
| `active` (default) | the active local frame, or the robot's zero when none is active |
| `robot` | the robot's own zero |
| `local` | a local frame, named with `local=`. Naming one is enough; `zero=local` can be left out |
| `current` | where the tool is when the step starts, with the axes of the active local frame |

A rotated or tilted local frame turns the whole path with it. The zero is fixed when the step
starts. The tool keeps its angle unless the file gives `A` or `C`.

```srs
GcodeProgram "bracket.nc", local=Fixture1
GcodeProgram "engrave.nc", zero=current
```

## Codes

| Code | What it does |
|---|---|
| `G0` | Rapid move at the configured rapid speed |
| `G1` | Straight move at the feed `F` (per minute) |
| `G2` `G3` | Clockwise and counter-clockwise arc or helix, by centre (`I J K`) or radius (`R`) |
| `G4 P…` | Wait, in **seconds** |
| `G17` `G18` `G19` | Arc plane: XY, ZX, YZ |
| `G20` `G21` | Inches, millimetres |
| `G28` | Run the homing sequence. Axis words on the line are ignored, and a second `G28` with no move in between does nothing |
| `G90` `G91` | Absolute and relative positions |
| `G90.1` `G91.1` | Arc centres as positions, or measured from the arc's start (the default) |
| `G92`, `G10 L20 P1` | Call the current position X, Y, Z. `G92.1` and `G92.2` undo it |
| `G80` | End the motion mode; the next move needs `G0` to `G3` |
| `M0` `M1` | Pause until Continue |
| `M2` `M30` | End of the program. Turns both outputs off |
| `M3` `M4` `M5` | Spindle or laser on, on, off |
| `M7` `M8` `M9` | Coolant or torch on, on, off |
| `M6` | Tool change. The first is skipped (that tool is taken to be fitted); a later one for another tool turns both outputs off and asks the operator |

`A` or `C` drives one extra axis, in degrees or mm; see [The A axis](#the-a-axis). Comments in `( )` or after `;`, `%` lines, line numbers
(`N`), program numbers (`O`) and checksums (`*nn`) are skipped.

### The A axis

The step's `a` field (`gcodeAxis`) sets what `A` (or `C`) drives. In the app it is **A Axis** on the
program:

| `a=` | What happens |
|---|---|
| `default` | The robot's own setting, Robot › Configure › G-code › **A Axis** |
| `tool` | Turns the tool (RZ), measured from the zero's axes |
| `joint4` | Joint 4 as an axis of its own: its motor drives something other than the tool, such as a turntable |
| `aux` | An auxiliary axis (`device=`, `axis=`), such as a turntable or a linear rail. The tool keeps its angle |

```srs
GcodeProgram "part.nc", a=joint4
GcodeProgram "part.nc", a=aux, device=AUX_1, axis=2
```

The robot's setting is `joint4Separate`, or `gcodeAxisDeviceId` with `gcodeAxisIndex`; neither is the
tool. Streams always use it.

`A` is in degrees, except on a Linear auxiliary axis, where it is in mm (inches after `G20`).

Joint 4 on its own and an auxiliary axis have a position of their own: the zero does not change it, and
`A-270` to `A0` goes back 270. X, Y and Z stay where the file puts them, so the file has to allow for how
the axis moves the part.

The robot and the axis move together and finish together, in cuts as well as rapids. On a line of its
own the speed runs along the millimetres and degrees combined, so `G1 X3 A90` moves A at nearly `F`
per minute.

- **Joint 4** is driven by the robot's own board, so it is exactly in step and also moves during arcs
  and joined moves. RZ becomes joint 4's own angle, and the tool stays square to the arm. With
  `a=joint4` that lasts while the step runs (a stopped program still counts) and then goes back. The
  `joint4Separate` setting applies to everything the robot does, jogging included.
- **An auxiliary axis** has its own board. Its speed and ramps are matched to the robot's, which keeps
  the two within a few milliseconds. The move slows down when the axis would pass
  `gcodeAxisMaxSpeed` or `gcodeAxisAccel`. Each move that drives it ends in a stop, and an arc cannot
  drive it. A file that uses it is refused when its board is not connected.

`A0` is wherever the axis reads 0: set it on the axis's own page, or for joint 4 by homing it or setting
its position.

**Ignored**, because skipping them changes nothing: `G40 G49 G54 G61 G61.1 G64 G94 G97 G98 G99`,
`M48 M49`, and `G43` with its `H` (the robot's active tool already sets the tool length).
The check lists the ones worth knowing about.

**Refused**: everything else. The common ones are drilling cycles (`G73`, `G81` to `G89`: turn
canned cycles off in the CAM post processor), cutter compensation (`G41 G42`: compensate in the CAM
program), other work offsets (`G55` to `G59`), machine coordinates (`G53`), probing (`G38`),
subprograms (`M98`), variables and expressions (`#1`, `[1+2]`), and extruders (`E`).

## Speed and corners

- `F` is per minute and is modal. Until the file gives one, the configured default feed is used.
- The speed override applies, as in any program.
- Moves at the same feed run on into each other without stopping when the corner between them is 30°
  or less. That is what makes a curve built from short lines smooth. The corner is rounded by at most
  the path tolerance.
- A sharper corner is reached exactly, with a stop. So are changes of feed and the ends of rapids.
- Arcs are cut into lines no further than the path tolerance from the true arc.

## Spindle or laser, coolant or torch

`M3` and `M4` switch the configured output on and `M5` switches it off. The speed `S` is not sent
anywhere, except that `S0` counts as off and a later `S` above 0 as on again, which is how laser
files blank the beam.

`M7` and `M8` switch a second output on and `M9` switches it off. It is made for coolant, and works for
anything else a machine has wired there, such as a welding torch or a pump.

Both outputs also go off when the program ends, fails or is aborted, and while it is stopped.
Continue switches them on again straight away, so with a spindle that needs time to spin up, back the
tool out of the cut before continuing.

## Settings

Robot › Configure › G-code. The keys are in `robot-config.json`.

| Setting | Key | Default |
|---|---|---|
| Spindle or laser output | `gcodeSpindleOutputType` | `none` (`stb`, `relay`) |
| Output number | `gcodeSpindleOutputPin` | 1 |
| Coolant or torch output | `gcodeCoolantOutputType` | `none` (`stb`, `relay`) |
| Output number | `gcodeCoolantOutputPin` | 1 |
| What A drives, unless the program says | `joint4Separate`, `gcodeAxisDeviceId`, `gcodeAxisIndex` | the tool |
| Top speed of an auxiliary A axis | `gcodeAxisMaxSpeed` | 90 °/s or mm/s |
| Its acceleration | `gcodeAxisAccel` | 360 °/s² or mm/s² |
| Rapid speed | `gcodeRapidSpeed` | 100 mm/s |
| Default feed | `gcodeDefaultFeed` | 50 mm/s |
| Path tolerance | `gcodeArcToleranceMm` | 0.1 mm |
| Network stream | `gcodeStreamTcpEnabled` | off |
| Stream port | `gcodeStreamTcpPort` | 8500 |

Changes to the stream settings need a controller restart.

## Files and commands

Files are in the `gcode/` data folder (`.nc .gcode .tap .ngc .txt`) and are part of a backup.

- `POST /gcode?name=<file>`: the body is the text. Replaces a file of that name.
- `GET /gcode`, `GET /gcode/<name>`, `DELETE /gcode/<name>`

Both commands take `gcodeZero`, `localId`, `localName`, `gcodeAxis`, `auxDeviceId` and `auxAxisIndex` as well, with the same meaning as on the
step.

- `ValidateGcodeFile { name }` or `{ text }` checks without moving. It answers `valid`, `error` and
  `line`, `lines`, `moves`, `seconds` (an estimate), `notes`, `min` and
  `max` (the size, in the file's coordinates), and `cutPaths` and `rapidPaths` (the path from above,
  as flat x, y lists). With `path: true` it also answers `path`: the run in 3D as rows of numbers in
  `data`, one row per position, with the columns named in `fields` (`t` in seconds, the position in
  robot coordinates, `line`, `kind` 0 cut / 1 rapid / 2 start of a new path, and the joints as in
  `GetStatus`), and `zero`, the frame of X0 Y0 Z0.
- `RunGcodeFile { name }` runs a stored file without making a program for it.

## Streaming

A stream sends one line and waits for `ok` or `error:<reason>`. While it is open no program can
start, and it cannot open while one runs.

- A move is answered once at most 16 moves are waiting, so the sender keeps pace with the robot.
- `M3`, `M5`, `G4`, `G28` and pauses first wait for the moves before them.
- An error in a line skips that line only. An error while moving (out of reach, the e-stop) stops the
  stream.
- An arc runs smoothly. Separate lines each end in a stop, because the next line is not known yet;
  run curves made of short lines as a file instead.
- `M0`, `M1` and a second tool change hold until `~`.
- The zero is the active local frame, or the robot's zero.

These single characters are read at once, whatever is waiting:

| Character | What it does |
|---|---|
| `?` | Replies `<Idle\|Run\|Hold\|Home\|Alarm\|MPos:x,y,z\|A:a>` |
| `!` or Ctrl-X (`0x18`) | Stops the robot and turns both outputs off. Every line is then refused, including the ones already sent, until `$X` |
| `~` | Continue after a pause |

`$H` homes. There is no hold that can be resumed part way through a move.

**TCP** (off by default): connect to port 8500, for example with `nc <robot-ip> 8500`. It has no
password, so anyone on the network can move the robot with it; turn it on only on a network you trust.

**WebSocket**: `ws://<robot-ip>:9000/gcode/stream`, with lines as text frames ending in a newline.

Closing the connection stops the robot and turns both outputs off.
