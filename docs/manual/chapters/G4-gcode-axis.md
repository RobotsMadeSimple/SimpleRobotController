# The A Axis

`A` drives one extra axis along with X, Y and Z. `C` means the same. What that axis is depends on the
machine: it can turn the tool, a turntable or a rotary chuck, or slide a part along a rail.

Tap **A Axis** in the program to choose what `A` drives:

| Choice | What moves | `A` is in |
|---|---|---|
| **Robot's setting** | Whatever is chosen on the Configure page. New programs start with this | |
| **Tool** | The tool on the robot | Degrees |
| **Joint 4 on its own** | Whatever the joint 4 motor drives. The tool stays fixed to the arm | Degrees |
| An auxiliary axis | A motor on an auxiliary board | Degrees if it is Rotary, mm if it is Linear |

An auxiliary axis shows up in the list once its type is set to Rotary or Linear on the I/O page. With
`G20`, a Linear axis is in inches.

```gcode
G0 X-3 Y7 A-90    ; travel and move A at the same time
G1 X3 F300        ; cut
G1 X-3 A-180      ; cut while A moves
```

The robot and the axis start together and finish together. The next line waits for both.

## Setting A0

`A0` is where the axis reads 0. For joint 4, home it or set its position. For an auxiliary axis, use
**Zero** on its own page.

Positions are followed exactly as written. On a rotary axis, going from `A-270` to `A0` turns back
270°, not on by 90°.

The program's zero moves X, Y and Z only. They also do not follow the A axis, so when it moves the
part, the file has to allow for that. CAM programs that support a fourth axis do this.

## Speed

On a line with both, `F` runs along the whole move, with one degree counting as one millimetre.
`G1 X3 A90 F300` moves A by about 300 in a minute and the tool moves slowly. Raise `F` on such lines if
that is too slow.

## Joint 4 or an auxiliary axis

| | Joint 4 | Auxiliary axis |
|---|---|---|
| Timing | Exactly in step with the robot | Within a few milliseconds, from its own board |
| Curves of short lines that move A | Smooth | Stops after each line |
| Moving A during an arc | Yes | No, the check refuses it |
| Speed limit | Joint 4's own | **A Axis Max Speed** and **A Axis Acceleration** on the Configure page |

A program set to **Joint 4 on its own** uses it that way only while its G-code runs. Afterwards joint 4
turns the tool again. If its motor always drives something else, choose this on the Configure page
instead, so jogging and every other program know about it too.

> If the A axis moves the part, lift the tool clear before a long move. Corners of a turning part reach
> further out than its sides.

## Seeing the axis turn

The 3D view can draw a rotary table with the work on it. Open **Space > 3D View > Edit scene**, open a
package and choose **Add Prop > Rotary table**. **Turned by** is the axis that turns it: joint 4 when it
is an axis of its own, or an auxiliary axis set up as Rotary. A part whose **Sits on** is the table turns
with it. The table follows the real axis, and A when you play a G-code program back.

A welding torch for the picture is on the tool's own page: **Space > Tools**, then **Add welding torch**.
It also sets the tool's TCP to the end of the wire.
