using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;

namespace Controller.RobotControl.Gcode
{
    /// <summary>
    /// Reads a whole file without moving anything: the first line that cannot be run, and what the run
    /// will look like. Every run does this first, so a bad code on line 900 is found before line 1
    /// moves. Reach is not looked at here: as in any program, each move is checked just before it runs.
    /// </summary>
    public sealed class GcodeCheck
    {
        /// <summary>Points kept for the preview, over all its lines.</summary>
        private const int MaxPreviewPoints = 6000;

        public string? Error { get; private set; }
        public int     ErrorLine { get; private set; }

        public int    Lines { get; private set; }
        public int    Moves { get; private set; }
        /// <summary>Steps the run will report as progress.</summary>
        public int    Steps { get; private set; }
        public double Seconds { get; private set; }
        public IReadOnlyList<string> Notes { get; private set; } = [];
        /// <summary>Smallest and largest target in the file's coordinates; null with no moves.</summary>
        public double[]? Min { get; private set; }
        public double[]? Max { get; private set; }

        /// <summary>The path seen from above as flat x,y,x,y… lists, in the file's coordinates.</summary>
        public List<List<double>> CutPaths   { get; } = [];
        public List<List<double>> RapidPaths { get; } = [];
        /// <summary><see cref="CutPaths"/> in robot coordinates (the monitor's preview).</summary>
        public List<List<double>> CutPathsRobot { get; } = [];

        public bool Ok => Error == null;

        /// <param name="accel">Used for the time estimate only.</param>
        /// <param name="timeline">Filled with where the tool is when, if given.</param>
        public static GcodeCheck Run(string text, GcodeOptions options, GcodeOutputs outputs, GcodeZero zero, Vector6 start,
                                     double accel = 500, GcodeTimeline? timeline = null)
        {
            var c       = new GcodeCheck { Lines = GcodeToSteps.SplitLines(text).Count() };
            var interp  = GcodeToSteps.NewInterpreter(options, zero, start);
            var preview = new Preview();
            Vector6? at = start;
            double runLength = 0, turned = zero.Rotary.IsAux ? zero.Rotary.Angle() : 0;
            bool joined = false;
            timeline?.Start(0, start, 0, turned);

            try
            {
                foreach (var step in GcodeToSteps.Generate(text, options, outputs, zero, start, interpreter: interp))
                {
                    c.Steps++;
                    if (step.Type == StepType.Wait)
                    {
                        c.Seconds += (step.WaitMs ?? 0) / 1000.0;
                        timeline?.Wait(c.Seconds, step.GcodeLine);
                    }
                    if (step.Type == StepType.RunHoming) { at = null; preview.Break(); }
                    if (step.WorldTarget is not { } to) continue;

                    c.Moves++;
                    double turn = (step.GcodeTurn?.Degrees ?? turned) - turned;
                    turned += turn;
                    if (step.GcodePositionKnown)
                    {
                        if (at is { } from)
                        {
                            preview.Add(zero, from, to, step.GcodeRapid);
                            double speed = step.Speed ?? options.DefaultFeedMmPerSec, ramp = accel;
                            double length = from.Distance3(to);
                            // A move on its own runs its speed along the turning too; a joined path along X, Y and Z.
                            if (!joined && step.Blend != true)
                            {
                                double rz = to.RZ - from.RZ;
                                length = Math.Sqrt(length * length + rz * rz);
                                if (step.GcodeTurn is { } t)
                                {
                                    var plan = t.Plan(length, turn, speed, ramp, ramp);
                                    (length, speed, ramp) = (plan.Length, plan.Speed, plan.Accel);
                                }
                            }
                            runLength += length;
                            joined = step.Blend == true;
                            timeline?.Move(to, step.GcodeLine, step.GcodeRapid, runLength, turned);
                            if (step.Blend != true)
                            {
                                double time = MoveTime(runLength, speed, ramp);
                                timeline?.EndRun(c.Seconds, time);
                                c.Seconds += time;
                                runLength = 0;
                            }
                        }
                        else timeline?.Start(c.Seconds, to, step.GcodeLine, turned);
                    }
                    at = step.GcodePositionKnown ? to : null;
                }
            }
            catch (GcodeException ex)
            {
                c.ErrorLine = ex.Line;
                c.Error     = $"Line {ex.Line}: {ex.Message}";
            }

            if (c.Moves > 0) (c.Min, c.Max) = interp.Range();
            c.Notes = interp.Notes.ToList();
            if (interp.SpindleUsed && !outputs.Spindle.Enabled)
                c.Notes = [.. c.Notes, "M3, M4 and M5 do nothing yet: no spindle or laser output is set on the Configure page."];
            if (interp.CoolantUsed && !outputs.Coolant.Enabled)
                c.Notes = [.. c.Notes, "M7, M8 and M9 do nothing yet: no coolant or torch output is set on the Configure page."];
            preview.Finish(c);
            return c;
        }

        // One accelerate / cruise / brake move.
        private static double MoveTime(double length, double speed, double accel)
        {
            if (length <= 0 || speed <= 0) return 0;
            if (accel <= 0) return length / speed;
            return length >= speed * speed / accel ? length / speed + speed / accel : 2 * Math.Sqrt(length / accel);
        }

        /// <summary>Collects the top-view path, then thins it to what a screen can show.</summary>
        private sealed class Preview
        {
            private readonly List<(bool Rapid, List<(Vector6 Robot, double X, double Y)> Points)> _lines = [];
            private bool _open;

            public void Break() => _open = false;

            public void Add(GcodeZero zero, Vector6 from, Vector6 to, bool rapid)
            {
                var b = zero.FromRobot(to);
                if (!_open || _lines[^1].Rapid != rapid)
                {
                    var a = zero.FromRobot(from);
                    _lines.Add((rapid, [(from, a.x, a.y)]));
                    _open = true;
                }
                var pts = _lines[^1].Points;
                if (Math.Abs(pts[^1].X - b.x) > 1e-6 || Math.Abs(pts[^1].Y - b.y) > 1e-6) pts.Add((to, b.x, b.y));
            }

            public void Finish(GcodeCheck c)
            {
                int total = _lines.Sum(l => l.Points.Count);
                int every = Math.Max(1, (int)Math.Ceiling(total / (double)MaxPreviewPoints));
                foreach (var (rapid, pts) in _lines)
                {
                    if (pts.Count < 2) continue;
                    var kept = pts.Where((_, i) => i % every == 0 || i == pts.Count - 1).ToList();
                    (rapid ? c.RapidPaths : c.CutPaths).Add(kept.SelectMany(p => new[] { Round(p.X), Round(p.Y) }).ToList());
                    if (!rapid) c.CutPathsRobot.Add(kept.SelectMany(p => new[] { Round(p.Robot.X), Round(p.Robot.Y) }).ToList());
                }
            }

            private static double Round(double v) => Math.Round(v, 3);
        }
    }
}
