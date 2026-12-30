# Positions and Zero

## Zero

The file's positions are measured from its zero, X0 Y0 Z0. Tap **Zero** in the program to choose where
that is:

| Choice | X0 Y0 Z0 is |
|---|---|
| **Robot zero** | The robot's own zero |
| **Where the tool is** | The tool's position when the program starts. Jog to the corner of the part, then run |
| A local frame | The frame's origin, turned the way the frame is turned |

Use a local frame for work that repeats. Teach it once on the fixture and every program that uses it
runs in the right place.

## Absolute and relative

`G90` makes positions absolute, measured from the zero. `G91` makes them relative, measured from where
the tool is. A program starts absolute.

```gcode
G90
G1 X10 F600   ; go to X10
G1 X10        ; already there, nothing happens
G91
G1 X10        ; go 10 further, to X20
```

An axis that is not on the line stays where it is.

## Units

`G21` is millimetres and `G20` is inches. The unit applies to positions, arc centres and feeds. A
program starts in millimetres. Angles stay in degrees.

## Changing the position in the program

`G92 X0 Y0 Z0` makes the tool's current position count as X0 Y0 Z0 from there on. Nothing moves.
`G92.1` goes back to the program's own zero.

```gcode
G0 X100 Y50
G92 X0 Y0     ; this corner is now X0 Y0
G1 X20 F600
G92.1         ; back to the program's zero
```

## Homing

`G28` runs the homing sequence. Axis letters on the line are ignored. After it, give a full position
before drawing an arc, because the arc needs to know where it starts.
