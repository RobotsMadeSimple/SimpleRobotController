# Points, Frames and Tools

Motion steps send the robot to **targets**. This chapter explains where targets come from and which
coordinate frame they are measured in.

## Positions

A position (a *pose*) has six values: `x y z` in millimetres and `rx ry rz` in degrees. Positions
are measured at the **tool centre point** (TCP) — the flange when no tool is active, the tool tip
when one is.

## Saved points

A **point** is a named, saved position. Points are taught by jogging the robot and pressing *Teach*
(or with Save Position from a program), and edited under **Space → Points**. Programs refer to them
by name; storage links them by id, so renaming a point does not break programs.

```srs
MoveL Pick1                 # by name
MoveL "Pick 1"              # a name with a space, quoted …
MoveL Pick_1                # … or in its underscore form
```

Every change to a point is recorded in the points history.

## Frames

![Coordinate frames. Left (top view): the world frame and a local frame (Fixture1) offset and turned 15°; a point taught in the local frame moves with it. Right (side view): the tool frame puts the TCP at the gripper tip.](../figures/frames.svg)

| Frame | What it is | Set with |
|---|---|---|
| **World** (base) | The robot's own coordinate system. | Always there; Clear Local returns to it. |
| **Local** | A named frame offset and turned from the world frame — a fixture, a tray, a machine. | [Set Local](#ref-SetLocal) for the moves that follow, or `local=` on one move. |
| **Tool** | The offset from the flange to the tool tip. | [Set Tool](#ref-SetTool). |

Use a local frame whenever a group of points belongs to something that can move: teach the points
in the local frame, and if the fixture moves, re-teach only the frame.

To measure a frame, open **Space → Locals**, tap **New Local** (or the frame) and then **Calibrate with the wizard**. The wizard has you touch the
origin, then a point along X, and for a tilted surface a point on the Y side, and works out the offset
and rotation. To measure a frame again after the fixture moved, open it and tap **Recalibrate with the
wizard**; programs that use it follow.

```srs
SetLocal Fixture1
MoveL here, offset=(x=10, y=10)   # 10 mm along the fixture's own x and y
ClearLocal
```

## Tools

A **tool** describes the gripper, probe or other end effector: the offset `x y z rx ry rz` from the
flange to its tip. With a tool active, targets are reached with the tip, and tool-frame offsets move
along the tool's own axes. Tools are edited under **Space → Tools**.

```srs
SetTool Gripper
MoveL Pick1          # the gripper tip goes to Pick1
SetTool Probe
MoveL Pick1          # now the probe tip goes there
```

## Targets

A move's target is one of:

| Target | Text | Notes |
|---|---|---|
| A saved point | `MoveL Pick1` | |
| An element of a Points list | `MoveL $pts[$i]` | The index is an expression. |
| A template naming a point | `MoveL "bin{$i}"`, `MoveL $target` | Filled in, then looked up by name; `pointNotFound` if nothing matches. |
| A grid cell | `MoveL grid Tray[$r, $c]` or `grid Tray[$n]` | See below. |
| A stack slot | `MoveL stack Bins[$i]` | See below. |
| Coordinates | `MoveL x=250, y=40, z=120, rz=90` | A position written out. An axis left out keeps its current value. |
| Point variable | `MoveL $pick` | The position held by a [point variable](#data). |
| Here | `MoveL here, offset=(z=20)` | No target: the move starts from the current position, so offsets are relative. |

## Offsets, overrides and frames on a move

![How a move target is built: the base target, then offset, then override, all in the active (or step) local frame; the tool offset applies in the tool frame at the end.](../figures/target-modifiers.svg)

| Modifier | Text | Effect |
|---|---|---|
| Offset | `offset=(x=…, z=…)` | Added to the target, per axis. |
| Override | `set=(z=30)` | Replaces an axis of the result outright. |
| Tool offset | `toolOffset=(z=-5)` | Applied in the tool frame at execution time — e.g. back off along the tool axis. |
| Local frame | `local=Fixture1` | Resolve this one move in another frame. |

Each axis value may be an expression: `offset=(z=$layer * 5)`.

## Grids and stacks

![A grid addresses cells by [row, col] or by index (row-major: index = row × columns + col). A stack addresses slots base + index × offset.](../figures/grid-stack.svg)

A **grid** is a base point plus a row offset and a column offset (and optionally a rotation about the
base's Z). Cell `[row, col]` is *base + row × row offset + col × column offset*. With a column count
set, a single index also works: `Tray[6]` is row 1, column 2 of a four-column grid.

A **stack** is a base point plus an offset per slot: slot *i* is *base + i × offset*. With a maximum
count set, the index wraps round.

In text, write the word `grid` or `stack`, then the name, then the cell in square brackets. Rows,
columns and slots count from 0, and any of them may be an expression:

```srs
var $i = 0

MoveL grid Tray[0, 0]             # first row, first column
MoveL grid Tray[1, 2]             # second row, third column
MoveL grid Tray[$i]               # by number, along each row in turn
JumpL grid Tray[$i], z=60         # a jump also needs its lift height
MoveL stack Bins[$i], speed=50    # a stack slot
```

A name with spaces is written with underscores or in quotes: `grid Parts_Tray[0]` or
`grid "Parts Tray"[0]`.

Both are edited under **Space**. The validator reports `untaughtGrid` (a warning) for a grid or stack
whose offsets are all zero — every cell would be the same position.

## Saving the current position

[Save Position](#ref-SavePosition) stores where the robot is in a saved point:

```srs
SavePosition Pick1         # overwrite (or create) the saved point
```

To keep it in a variable instead, use [Set Variable](#ref-SetVariable) with `here`,
the robot's position when the step runs:

```srs
var $pick: point
var $taught: list[point]
$pick = here
$taught.append(here)       # build a path by teaching
$taught[0] = here          # change one point of the list
```

`lastTarget` in place of `here` is the last commanded position.

The position is expressed in the program's active local frame, so moving to it later under the same
local lands on the same spot.
