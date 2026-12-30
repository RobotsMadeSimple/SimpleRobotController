using System;
using System.Collections.Generic;
using System.Linq;

namespace Controller.RobotControl.Gcode
{
    /// <summary>A robot output that G-code switches.</summary>
    public readonly record struct GcodeOutput(string Type, int Pin)
    {
        /// <summary>"none" (default) means the codes are read but do nothing physical.</summary>
        public bool Enabled => !string.Equals(Type, "none", StringComparison.OrdinalIgnoreCase)
                               && !string.IsNullOrWhiteSpace(Type);
    }

    /// <summary>The outputs a run uses: <paramref name="Spindle"/> for M3, M4 and M5, and
    /// <paramref name="Coolant"/> for M7, M8 and M9 (coolant, or whatever is wired there: a torch, a pump).</summary>
    public readonly record struct GcodeOutputs(GcodeOutput Spindle, GcodeOutput Coolant = default);

    /// <summary>
    /// Where a file's X0 Y0 Z0 is: a rigid frame in robot coordinates, fixed when the G-code starts.
    /// </summary>
    public sealed class GcodeZero
    {
        private readonly Vector6 _frame;
        private readonly double  _rx, _ry; // the tool's tilt, which G-code never changes
        private double _rz;                // the tool's angle, kept while A turns something else

        /// <param name="frame">The zero frame in robot coordinates (<see cref="Vector6.Zero"/> = the robot's own zero).</param>
        /// <param name="live">Where the tool is now.</param>
        /// <param name="isToolPosition">The zero was put where the tool is.</param>
        public GcodeZero(Vector6 frame, Vector6 live, bool isToolPosition = false)
        {
            _frame = frame;
            _rx = live.RX; _ry = live.RY; _rz = live.RZ;
            IsToolPosition = isToolPosition;
        }

        public bool IsToolPosition { get; }

        /// <summary>What A drives. Anything but the tool has a position of its own, which the zero frame does not change.</summary>
        public GcodeRotary Rotary { get; init; } = GcodeRotary.Tool;

        /// <summary>The robot moved on its own (homing, a stop): keep the tool at the angle it has now.</summary>
        public void KeepToolAngle(Vector6 live) => _rz = live.RZ;

        /// <summary>X0 Y0 Z0 and its axes, in robot coordinates.</summary>
        public Vector6 Frame => _frame;

        /// <summary>The zero at the tool, with the axes of <paramref name="local"/> when one is active.</summary>
        public static GcodeZero AtTool(Vector6 live, Vector6? local, GcodeRotary? rotary = null) =>
            new(new Vector6(live.X, live.Y, live.Z, local?.RX ?? 0, local?.RY ?? 0, local?.RZ ?? 0), live, isToolPosition: true) { Rotary = rotary ?? GcodeRotary.Tool };

        public Vector6 ToRobot(double x, double y, double z, double a)
        {
            var p = LocalFrame.Apply(_frame, new Vector6(x, y, z, _rx, _ry, a));
            return Rotary.Kind switch
            {
                GcodeRotaryKind.Joint4 => new Vector6(p.X, p.Y, p.Z, p.RX, p.RY, a),
                GcodeRotaryKind.AuxAxis     => new Vector6(p.X, p.Y, p.Z, p.RX, p.RY, _rz),
                _                           => p,
            };
        }

        public (double x, double y, double z, double a) FromRobot(Vector6 p)
        {
            var v = LocalFrame.Inverse(_frame, p);
            return (v.X, v.Y, v.Z, Rotary.Kind switch
            {
                GcodeRotaryKind.Joint4 => p.RZ,
                GcodeRotaryKind.AuxAxis     => Rotary.Angle(),
                _                           => v.RZ,
            });
        }
    }

    /// <summary>
    /// Expands G-code text into executable <see cref="ProgramStep"/>s, one at a time: moves become
    /// MoveL steps with a fixed robot-coordinate target, dwell a Wait, spindle and coolant a SetOutput, M0 a
    /// PauseProgram, a tool change a Prompt and G28 a RunHoming.
    /// </summary>
    /// <remarks>
    /// Two neighbouring feed moves are joined without a stop when they run at the same speed and the
    /// corner between them is slight (<see cref="MaxBlendTurnDeg"/>), so a curve made of short lines
    /// runs smoothly while a real corner is still reached exactly. A line that cannot be run throws
    /// <see cref="GcodeException"/> with its number; <see cref="GcodeCheck"/> finds those first.
    /// </remarks>
    public static class GcodeToSteps
    {
        /// <summary>Corners sharper than this are reached exactly, with a stop.</summary>
        public const double MaxBlendTurnDeg = 30;

        /// <summary>Longest run of joined moves; the robot stops briefly after it. Keeps memory bounded.</summary>
        public const int MaxRun = 5000;

        /// <param name="afterHoming">Reads where the robot is once a G28 has run. Called when the step
        /// after a RunHoming is asked for, so the caller must have finished homing by then. Null when
        /// only checking.</param>
        /// <param name="idPrefix">The G-code step's id. A step's own id is this, the line and a count
        /// ("abc#12.3"), so the monitor can show which line is running.</param>
        public static IEnumerable<ProgramStep> Generate(string gcodeText, GcodeOptions options, GcodeOutputs outputs,
            GcodeZero zero, Vector6 start, Func<Vector6>? afterHoming = null, GcodeInterpreter? interpreter = null, string idPrefix = "gcode")
        {
            var interp = interpreter ?? NewInterpreter(options, zero, start);
            int nextId = 0, lineNo = 0;
            string NewId() => $"{idPrefix}#{lineNo}.{++nextId}";

            var rotary = zero.Rotary;
            double turnedTo = rotary.IsAux ? rotary.Angle() : 0; // where the auxiliary axis was last sent
            Vector6? at = start;                 // where the previous move ends (null = not known)
            (ProgramStep step, Vector6 from, Vector6 to)? held = null; // waits for the next move, to know if it blends
            int run = 0;

            foreach (var raw in SplitLines(gcodeText))
            {
                lineNo++;
                IReadOnlyList<GcodeOp> ops;
                try { ops = interp.Feed(raw); }
                catch (GcodeException ex) { throw new GcodeException(ex.Message, lineNo); }
                if (ops.Count == 0) continue;

                string caption = $"Line {lineNo}: {Shorten(raw)}";
                bool arc = ops.Count(o => o.Kind == GcodeOpKind.Move) > 1;
                foreach (var op in ops)
                {
                    if (op.Kind == GcodeOpKind.Move)
                    {
                        var to = zero.ToRobot(op.X, op.Y, op.Z, op.A);
                        bool turns = rotary.IsAux && Math.Abs(op.A - turnedTo) > 1e-6;
                        if (turns && TurnProblem(rotary, arc) is { } problem) throw new GcodeException(problem, lineNo);
                        if (at is { } here && op.PositionKnown && SamePose(here, to) && !turns) continue; // already there
                        var step = new ProgramStep
                        {
                            Id = NewId(), Type = StepType.MoveL, Caption = caption,
                            Speed = op.Rapid ? options.RapidSpeedMmPerSec : op.FeedMmPerSec ?? options.DefaultFeedMmPerSec,
                            WorldTarget = to, GcodeLine = lineNo, GcodeRapid = op.Rapid,
                            GcodePositionKnown = op.PositionKnown,
                            GcodeTurn = turns ? rotary.TurnTo(op.A) : null,
                        };
                        if (turns) turnedTo = op.A;
                        if (held is { } h)
                        {
                            if (run < MaxRun && Joins(h, step, to, options, out double radius))
                            {
                                h.step.Blend       = true;
                                h.step.BlendRadius = radius;
                                run++;
                            }
                            else run = 0;
                            yield return h.step;
                        }
                        // Without a known start there is no direction to blend from.
                        if (at is { } from && op.PositionKnown) held = (step, from, to);
                        else { held = null; run = 0; yield return step; }
                        at = op.PositionKnown ? to : null;
                        continue;
                    }

                    if (op.Kind == GcodeOpKind.SetPosition) continue; // the interpreter has it
                    if (held is { } last) { held = null; run = 0; yield return last.step; }

                    switch (op.Kind)
                    {
                        case GcodeOpKind.Dwell:
                            yield return new ProgramStep
                            {
                                Id = NewId(), Type = StepType.Wait, Caption = caption, GcodeLine = lineNo,
                                WaitMode = "time", WaitMs = (int)Math.Round(op.DwellMs),
                            };
                            break;
                        case GcodeOpKind.Spindle:
                            if (outputs.Spindle.Enabled) yield return OutputStep(NewId(), op.On, outputs.Spindle, caption, lineNo);
                            break;
                        case GcodeOpKind.Coolant:
                            if (outputs.Coolant.Enabled) yield return OutputStep(NewId(), op.On, outputs.Coolant, caption, lineNo);
                            break;
                        case GcodeOpKind.Pause:
                            yield return new ProgramStep { Id = NewId(), Type = StepType.PauseProgram, Caption = caption, GcodeLine = lineNo };
                            break;
                        case GcodeOpKind.ToolChange:
                            yield return new ProgramStep
                            {
                                Id = NewId(), Type = StepType.Prompt, Caption = caption, GcodeLine = lineNo,
                                PromptTitle   = "Tool change",
                                PromptMessage = op.Tool is { } n ? $"Fit tool {n}, then continue." : "Change the tool, then continue.",
                                PromptButtons = ["Continue"],
                            };
                            break;
                        case GcodeOpKind.Home:
                            yield return new ProgramStep { Id = NewId(), Type = StepType.RunHoming, Caption = caption, GcodeLine = lineNo };
                            at = null;
                            if (afterHoming != null)
                            {
                                var home = afterHoming();
                                zero.KeepToolAngle(home);
                                var p = zero.FromRobot(home);
                                interp.SetPosition(p.x, p.y, p.z, p.a);
                                at = home;
                            }
                            break;
                        case GcodeOpKind.End:
                            yield break; // M2/M30: anything after it is not run
                    }
                }
            }

            if (held is { } final) yield return final.step;
            // A file with no M5, M9 or M30 at its end must not leave a laser or a torch on.
            if (interp.SpindleOn && outputs.Spindle.Enabled)
                yield return OutputStep(NewId(), false, outputs.Spindle, "G-code finished: output off", lineNo);
            if (interp.CoolantOn && outputs.Coolant.Enabled)
                yield return OutputStep(NewId(), false, outputs.Coolant, "G-code finished: output off", lineNo);
        }

        public static GcodeInterpreter NewInterpreter(GcodeOptions options, GcodeZero zero, Vector6 start) =>
            new(options, zero.FromRobot(start), zero.IsToolPosition) { LinearA = zero.Rotary.Linear };

        /// <summary>Why a line can't move the auxiliary axis, or null.</summary>
        internal static string? TurnProblem(GcodeRotary rotary, bool arc) =>
            rotary.Problem ?? (arc ? "An arc can't move A at the same time when A is an auxiliary axis. Use G1 moves instead" : null);

        private static ProgramStep OutputStep(string id, bool on, GcodeOutput output, string caption, int line) => new()
        {
            Id = id, Type = StepType.SetOutput, Caption = caption, GcodeLine = line, GcodeOutput = true,
            OutputCard = output.Type, OutputNumber = output.Pin, OutputValue = on,
        };

        // Whether the held move runs on into the next one, and the corner radius that keeps the path
        // within tolerance. (A path of joined moves runs at one speed, so the speeds must match.)
        private static bool Joins((ProgramStep step, Vector6 from, Vector6 to) held, ProgramStep next, Vector6 nextTo,
                                  GcodeOptions options, out double radius)
        {
            radius = 0;
            if (held.step.GcodeRapid || next.GcodeRapid || held.step.Speed != next.Speed) return false;
            // An auxiliary axis turns with one move at a time.
            if (held.step.GcodeTurn != null || next.GcodeTurn != null) return false;
            // A joined path keeps its speed along X, Y and Z, whatever that asks of the turning.
            if (TurnsTooFast(held.from, held.to, held.step, options) || TurnsTooFast(held.to, nextTo, next, options)) return false;
            return CornerRadius(held.from, held.to, nextTo, options.ArcToleranceMm, out radius);
        }

        private static bool TurnsTooFast(Vector6 from, Vector6 to, ProgramStep step, GcodeOptions options) =>
            Math.Abs(to.RZ - from.RZ) * (step.Speed ?? 0) > from.Distance3(to) * options.RapidSpeedMmPerSec + 1e-9;

        /// <summary>The blend radius for the corner at <paramref name="b"/>, or false when the corner is
        /// too sharp to round (or a leg has no length, like a move that only turns the tool).</summary>
        internal static bool CornerRadius(Vector6 a, Vector6 b, Vector6 c, double tolerance, out double radius)
        {
            radius = 0;
            double l1 = a.Distance3(b), l2 = b.Distance3(c);
            if (l1 < 1e-6 || l2 < 1e-6) return false;
            double cos = ((b.X - a.X) * (c.X - b.X) + (b.Y - a.Y) * (c.Y - b.Y) + (b.Z - a.Z) * (c.Z - b.Z)) / (l1 * l2);
            double turn = Math.Acos(Math.Clamp(cos, -1, 1));
            if (turn > MaxBlendTurnDeg * Math.PI / 180) return false;
            // An arc of radius r cuts a corner of angle t by r·(1/cos(t/2) − 1).
            double cut = 1 / Math.Cos(turn / 2) - 1;
            radius = cut < 1e-9 ? 1000 : Math.Clamp(Math.Max(1e-3, tolerance) / cut, 0.001, 1000);
            return true;
        }

        private static bool SamePose(Vector6 a, Vector6 b) => a.Distance3(b) < 1e-6 && Math.Abs(a.RZ - b.RZ) < 1e-6;

        private static string Shorten(string raw)
        {
            var s = raw.Trim();
            return s.Length <= 60 ? s : s[..57] + "…";
        }

        internal static IEnumerable<string> SplitLines(string text)
        {
            if (string.IsNullOrEmpty(text)) yield break;
            using var reader = new System.IO.StringReader(text);
            while (reader.ReadLine() is { } line) yield return line;
        }
    }
}
