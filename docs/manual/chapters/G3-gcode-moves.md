# Moves and Speed

## Straight moves

| Code | Move |
|---|---|
| `G0 X Y Z` | Rapid: travel at the rapid speed set on the Configure page |
| `G1 X Y Z F` | Straight line at the feed `F` |

The motion code stays on until another replaces it, so the lines after a `G1` can be positions only:

```gcode
G1 X0 Y0 F600
X50
Y50
X0
Y0
```

Rapid moves also go in a straight line, so you can tell where the tool passes.

## Feed

`F` is the speed per minute: `F600` is 600 mm per minute, or 10 mm per second. It stays in force until
the next `F`. Before the first one, the default feed from the Configure page is used. The speed
override slows down feeds and rapids alike.

## Arcs

`G2` is clockwise and `G3` is counter-clockwise, seen from above. The arc starts where the tool is and
ends at X Y. Say where its centre is, or give its radius:

| Words | Meaning |
|---|---|
| `I J` | The centre, measured from the start of the arc along X and Y |
| `R` | The radius. A negative radius takes the long way round |

```gcode
G0 X0 Y0
G1 F600
G2 X20 Y0 I10 J0   ; half a circle, centre 10 mm to the right of the start
G3 X40 Y0 R10      ; half a circle the other way, by radius
G2 I-10 J0         ; a full circle back to the same point
```

Add a `Z` to make a helix. For a full circle use `I` and `J`; a radius alone does not say where it is.

`G17`, `G18` and `G19` choose the plane arcs are drawn in: XY, ZX or YZ. ZX uses `I` and `K`, and YZ
uses `J` and `K`.

## Corners

When two moves at the same feed meet at 30° or less, the robot runs through without stopping. That is
what makes a curve built from short lines smooth. The corner is rounded by at most the path tolerance
on the Configure page.

At a sharper corner the robot stops on the exact point and carries on. It also stops where the feed
changes and at the end of a rapid move.

## Waiting

`G4 P1.5` waits for 1.5 seconds. The time is always in seconds, so a file that means milliseconds
waits far too long; the check tells you when a wait looks wrong.
