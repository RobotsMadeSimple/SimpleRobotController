# Outputs, Tools and Pauses

## Spindle or laser

`M3` switches the output on and `M5` switches it off. `M4` also switches it on. Choose which output on
the Configure page, in the G-code section.

`S` is the speed. The robot does not send it anywhere, but `S0` counts as off and a later `S` above 0
as on again. Laser files use this to blank the beam.

## Coolant or torch

`M7` and `M8` switch a second output on and `M9` switches it off. It does whatever you wire to it: a
coolant pump, a vacuum or a welding torch.

```gcode
M7            ; torch on
G4 P0.3       ; let it start
G1 X50 F300
M9            ; torch off
```

## When the program stops

Both outputs go off when the program ends, fails or is stopped. **Continue** switches them on again
straight away. If the tool needs time to spin up, back it out of the cut before continuing.

## Tool changes

`M6 T2` turns both outputs off and asks you to fit tool 2. The program waits until you confirm. The
first tool change in a program is skipped, because that tool is taken to be fitted already.

The tool length comes from the tool chosen on the robot, not from the file.

## Pause and end

| Code | What it does |
|---|---|
| `M0` `M1` | Pause until you press **Continue** |
| `M2` `M30` | End the program. Lines below it never run |

## Comments

Anything after `;` or inside `( )` is a comment. The robot skips it.
