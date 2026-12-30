# G-code Programs

A G-code program is a list of lines that the robot runs from top to bottom. Most come from a CAM
program; short ones are easy to write by hand.

```gcode
G21 G90            ; millimetres, absolute positions
G0 X0 Y0 Z10       ; travel to above the start
G1 Z-1 F300        ; go down slowly
G1 X50 F600        ; cut 50 mm along X
G0 Z10             ; lift
M30                ; end
```

## Making one

On the Programs page tap **New Program** and pick **G-code program**. Then either:

- tap **Load from a file** and pick the file from your CAM program, or
- tap **Add Step** and build it a line at a time.

Give it a name and tap **Save**. It then runs, stops and shows up in the list like any other program.

## Steps and text

Each step is one line of the G-code. Tap a step to change it, drag its bar to move it, and press and
hold to select several. The power button switches a line off without deleting it.

**Text** shows the same program as plain G-code, for typing or pasting. **Step** adds a line at the
cursor.

## The path

The page checks the code as you work and draws the path. Solid lines are cutting moves, dashed lines
are rapid moves, and the arrows mark X0 Y0 Z0. Press play to simulate the run. The real robot does not
move.

## What each program sets

| Setting | What it is |
|---|---|
| **Zero** | Where X0 Y0 Z0 sits. See [Positions and Zero](#gcode-zero). |
| **A Axis** | What `A` drives. See [The A Axis](#gcode-axis). |

Outputs, the rapid speed and the default feed are the same for every program. They are on the Robot
page under Configure, in the G-code section.

## G-code inside a larger program

To do something before or after the G-code, add a **G-code Program** step to a block program, or tap
**Add other steps** in the G-code program to turn it into one.

## Before the first run

1. Watch the simulation and read any notes under the path.
2. Check the zero. A wrong zero is the usual reason for a run in the wrong place.
3. Run it once with the tool well above the part, or with the speed override turned down.
