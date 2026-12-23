# STB4100 Loop Timing & Sensor Reads — Do Not Drift

**Status: load-bearing. Changing the timing in this section has broken homing
five times (PRs #110–#114). It was restored to the known-good PR #100 shape in
PR #115 (`d4dda23`), which fixed it on hardware. Read this before touching any
of the three loops below.**

**Update, 19 Dec 2026:** the motion loop is no longer unthrottled. It now sleeps
1 ms per pass — see "Motion loop pacing" below for why and for the homing
measurements that justified it. The two STB loops are unchanged.

## The three loops that must stay as they are

There are three independent `while(true)` loops involved in driving the motors
and reading the homing sensors. They are tuned as a set — changing one in
isolation is what caused every regression.

| Loop | File / method | Cadence that works |
|------|---------------|--------------------|
| Motion loop | `RobotController.MotionLoop` | One `Thread.Sleep(1)` per pass (was unthrottled until Dec 2026) |
| STB command (write) loop | `STB4100.ControlLoop` | Gated **5 ms** moving / **20 ms** idle, `Sleep(1)` between |
| STB status (read) loop | `STB4100.StatusLoop` | `GetStatus()` on a **≥20 ms** gate, `Sleep(15)` between |

Plus:

- `STB4100.GetStatus()` — a **plain blocking single read**. One report per call,
  applied immediately. No `ReadTimeout`, no drain loop, `void` return.
- `STB4100.Connect()` — does **not** set `_stream.ReadTimeout` (HidSharp default).
- The jog-stop handshake in `STB4100.Loop()` is the **original** three-state
  machine with **no** "cancel stop when motion resumes" guard.

## Why the motion loop was unthrottled (history)

At the PR #100 era, `RobotController.Loop()` contained its *own* `while(true)`
and never returned. The 4 ms `nextTick` gate that used to sit in `ControlLoop`
was therefore **dead code** — the motion loop, including `RunHoming()`'s sensor
checks, ran flat out. That is the configuration that homes reliably.

The current code keeps the modern single-pass `Loop()` (the test suite depends
on it) and a tick-level `try/catch`, but runs it **unthrottled** to reproduce
that same effective behaviour. `RunHoming` reacts to a sensor input on the
tick it sees it, so any latency added here becomes overshoot distance.

## Motion loop pacing (Dec 2026)

The unthrottled loop had two costs, both measured on the Windows laptop
(Celeron N4100, 4 cores):

- It used 100% of one core at all times, including with the robot idle. When
  anything else loaded the machine (a Windows Update install took 56% of it), the
  STB write loop was starved: writes of 20–60 ms, the board queue ran dry, and
  the sender surged to catch up.
- While moving it ran about 700,000 passes a second, and each pass allocates
  small objects (kinematics vectors, joint-limit windows). That was about 140 MB
  a second and about 27 gen0 collections a second, each pausing every thread —
  the main source of late packets.

The loop now does one `Thread.Sleep(1)` at the end of every pass, moving or
idle. The STB sender only takes one target every 5 ms and the board only reports
its inputs every 48 ms, so about 1 kHz loses nothing.

| | Unthrottled | Paced |
|---|---|---|
| Controller CPU, idle | 100% of a core | 12–15% |
| Controller CPU, jog test | 130% | 50% |
| Passes per second while moving | 700,000–1,200,000 | 340–690 |
| Allocated per 2 s of motion | 283 MB | 1 MB |
| gen0 collections per 2 s of motion | 55 | 0 |

Homing, real ASTRO on the laptop, five homes each, commanded travel past the
home value on the fast approach (average, range):

| Axis | Unthrottled | Paced |
|---|---|---|
| Vertical | 2.12 mm (1.5–3.2) | 2.13 mm (1.8–2.5) |
| Horizontal | 1.67 mm (1.3–2.3) | 1.75 mm (1.3–2.0) |
| Joint 1 | 1.80° (1.4–2.3) | 2.19° (1.6–2.6) |

All ten homes completed. The earlier attempt that broke homing (#112) was a 4 ms
gate, and it predates the Windows timer fix, when a 1 ms sleep could last about
15 ms. `Thread.Sleep(1)` relies on that fix (`KeepTimerResolution`) on Windows.

Rules for this loop now:

- Keep the wait at one `Thread.Sleep(1)`. Do not lengthen it or make it
  conditional without repeating the homing measurement above on hardware.
- With `STB_TRACE=1` the loop prints `[Motion trace]` every 2 s (passes per
  second and the longest gap between passes), and the STB trace prints gen0
  collections and megabytes allocated per window.

## What NOT to do (each of these was tried and broke homing)

- ❌ **Gate the motion loop** (4 ms tick). Delays sensor reaction → overshoot.
  (#112)
- ❌ **Full-throttle the STB *write* loop** (~1 kHz). The write rate *is* the
  board's report rate (one report per command). Flooding the reader backs up
  the HID input queue and starves the sensor inputs. (#112/#113)
- ❌ **Read continuously / drain-to-newest in `GetStatus`.** The drain loop
  livelocks when reports arrive faster than the read timeout — it keeps
  consuming and never applies the parse, so the homing switch is ignored while
  the axis drives through it. (#113)
- ❌ **Lower `ReadTimeout`** to make a drain terminate. Symptom of the above;
  don't set `ReadTimeout` at all. (#113)
- ❌ **Remove the idle `Sleep`s** from the STB loops. (#113)

## The one rule

The STB **write rate is the board's report rate**, and the reader consumes at
a fixed cadence. Keep the producer (write loop) bounded to what the consumer
(status loop) provably keeps up with — the 5 ms / 20 ms gating does exactly
that. Every overshoot regression came from breaking this balance, not from loop
cadence being "too slow."

## Motion profiles (S-curve) do not touch these loops

The optional jerk-limited S-curve profile (robot config `motionProfile: "scurve"`) only changes
the setpoints the profilers hand to `RunMotion` — upstream of all three loops. It adds no gate,
sleep or read to the motion loop and changes neither STB loop's cadence or sensor handling.
Homing keeps the trapezoid: `HomingSequencer`'s joint moves go through `IHomingHost.MoveJoints`,
which always builds a trapezoid profiler, and jogging keeps its own profilers.

## If homing overshoots again

It is almost certainly **not** these loops — they are the empirically-good
baseline. Look at the board side or the sensor wiring first, and measure
overshoot directly from the board's reported step counts (present in every
status report) before changing any timing here.

## Sliced sending (prototype, on by default on this branch)

Added December 2026 to remove chunky and sporadically jerky motion on Windows. The three loops above and
their gates are unchanged; what changed is what each Jog packet carries.

- The board plays one Jog packet per ~5 ms slice from a queue of up to 100 slices (0.5 s). Its clock runs
  about 0.45% slower than the PC's. Status reports arrive every 48 ms whatever the write rate.
- Before: each packet carried "whatever error has built up since the last packet", so a late tick (timer
  resolution, GC pause, scheduling) became one oversized packet and a lurch, and on long moves the board
  queue drifted to full, so motion continued 0.3-0.5 s after the last packet.
- Now (`SendSlices`): each packet is one fixed 5 ms slice of the planner's path, read from a timestamped
  history of targets 25 ms in the past. The board is kept about 8 slices (40 ms) ahead. Missed ticks are
  sent as extra equal slices, one per tick. The slice period is trimmed from the measured board queue so
  the queue does not creep. One packet may not differ from the previous by more than max(4, 25%) steps.
  If the sender falls more than 100 ms behind it skips forward and the limiter absorbs the difference.
  The history is reset whenever positions are re-declared (homing re-reference, SetHomed).
- Only status code 7 (first packet of the reset sequence) empties the board queue. ClearSteps, the Reset
  command and simply stopping do not. HardStop, e-stop and homing's StopAtSwitch do not send it yet.

Environment switches: `STB_SLICE=0` (old sending), `STB_LEAD_MS` (40), `STB_SLICE_DELAY_MS` (25),
`STB_SLICE_DRIFT=0`, `STB_SLICE_MAXSTEPS` (hard per-slice cap, off by default), `STB_SLICE_BACKLOG_MS` (100),
`STB_TRACE=1` (timing lines every 2 s), `STB_TIMER=0` (Windows timer fix off). `STB_DRYRUN` and
`STB_TEST_STOP_*` are bench-test hooks.

Tested on the real ASTRO, on Windows and on the Linux box (19 Dec 2026): homing, jogs, MoveJ arcs, MoveL
including a 727 mm line that reaches 1000 mm/s at 1500 mm/s2, radial strokes to 624 mm/s, trapezoid and
S-curve profiles, and a program of blended MoveL corners and blended JumpL moves. Across all of it: no
skipped slices, packet-to-packet change of 13 steps or less, board idle 40-121 ms after the last packet.

Known issue: a blended JumpL at 1000 mm/s / 1500 mm/s2 (trapezoid) produced vertical packets of 124, 155,
194 steps and then 116. The planner steps the vertical velocity where a blended jump hands over between
legs, and with no hard cap the 25%-per-slice limiter overshoots while catching up (194 steps per slice is
about 1450 mm/s). At 150 and 500 mm/s the same program was clean. Until the handover is fixed, keep blended
jumps at moderate speed, or set `STB_SLICE_MAXSTEPS`.

Not yet tested: vertical moves at high speed, joint 4, conveyor tracking, the CNC robot type, the ASTRO
Mini and the serial step board driver (which does not use this code).

## History

- `d4dda23` (PR #100) — the known-good baseline this section is pinned to.
- PRs #110, #111, #112, #113, #114 — successive attempts to "improve" this
  timing. Each compiled, passed tests, and regressed homing on hardware.
- PR #115 — wholesale restore of the PR #100 STB4100 file + unthrottled motion
  loop. Fixed homing.
